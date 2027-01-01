//! Runs a connection on its own thread, so that the GUI never waits for USB.

use std::sync::mpsc;
use std::thread::JoinHandle;
use std::time::Duration;

use tokio::sync::mpsc as async_mpsc;

use crate::protocol::{Command, Frame, FrameParser};
use crate::sim::SimulatedArm;
use crate::{Closed, Open, UsbError, UsbManager};

const SIM_TICK: Duration = Duration::from_millis(5);
const WRITE_TIMEOUT: Duration = Duration::from_secs(1);

/// What to connect to.
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum Target {
    Usb { id: nusb::DeviceId, name: String },
    Port(String),
    Simulator,
}

impl Target {
    pub fn name(&self) -> &str {
        match self {
            Target::Usb { name, .. } => name,
            Target::Port(path) => path,
            Target::Simulator => "Simulator",
        }
    }
}

/// Lists everything that can be connected to, the simulator last.
pub fn available_targets() -> Result<Vec<Target>, UsbError> {
    let mut manager = UsbManager::<Closed>::new();
    runtime()?.block_on(manager.refresh())?;
    let mut targets: Vec<Target> = manager
        .devices()
        .iter()
        .map(|d| Target::Usb { id: d.id(), name: d.name() })
        .collect();
    targets.push(Target::Simulator);
    Ok(targets)
}

#[derive(Debug)]
pub enum LinkEvent {
    /// Connected; the text names the device and the way the bytes take.
    Opened(String),
    Frame(Frame),
    /// Total number of frames with a bad CRC.
    CrcErrors(u64),
    /// The connection ended by itself. Nothing follows.
    Failed(String),
}

/// A connection. Dropping it sends what is still queued and closes the device.
pub struct Link {
    commands: Option<async_mpsc::UnboundedSender<Command>>,
    events: mpsc::Receiver<LinkEvent>,
    thread: Option<JoinHandle<()>>,
}

impl Link {
    /// Starts to connect.
    ///
    /// `wake` is called whenever new events are waiting.
    pub fn open(target: Target, wake: impl Fn() + Send + 'static) -> std::io::Result<Self> {
        let (commands, command_rx) = async_mpsc::unbounded_channel();
        let (event_tx, events) = mpsc::channel();
        let runtime = runtime()?;
        let thread = std::thread::Builder::new().name("robot-link".into()).spawn(move || {
            let result = runtime.block_on(async {
                let mut worker = Worker { commands: command_rx, events: &event_tx, wake: &wake };
                match target {
                    Target::Simulator => worker.simulate().await,
                    target => worker.run(connect(target).await?).await,
                }
            });
            if let Err(e) = result {
                let _ = event_tx.send(LinkEvent::Failed(e.to_string()));
                wake();
            }
        })?;
        Ok(Self { commands: Some(commands), events, thread: Some(thread) })
    }

    /// Queues a command. Fails if the connection is gone.
    pub fn send(&self, command: Command) -> bool {
        self.commands.as_ref().is_some_and(|tx| tx.send(command).is_ok())
    }

    pub fn poll(&self) -> impl Iterator<Item = LinkEvent> + '_ {
        self.events.try_iter()
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        // The worker empties the queue before it sees that the sender is gone.
        self.commands = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn runtime() -> std::io::Result<tokio::runtime::Runtime> {
    tokio::runtime::Builder::new_current_thread().enable_time().build()
}

async fn connect(target: Target) -> Result<UsbManager<Open>, UsbError> {
    let mut manager = UsbManager::<Closed>::new();
    match target {
        Target::Port(path) => manager.open_port(&path),
        Target::Usb { id, .. } => {
            manager.refresh().await?;
            let index = manager
                .devices()
                .iter()
                .position(|d| d.id() == id)
                .ok_or(UsbError::DeviceNotFound)?;
            manager.open(index).await
        }
        Target::Simulator => Err(UsbError::DeviceNotFound),
    }
}

struct Worker<'a> {
    commands: async_mpsc::UnboundedReceiver<Command>,
    events: &'a mpsc::Sender<LinkEvent>,
    wake: &'a dyn Fn(),
}

impl Worker<'_> {
    fn emit(&self, event: LinkEvent) {
        let _ = self.events.send(event);
        (self.wake)();
    }

    fn receive(&self, parser: &mut FrameParser, data: &[u8]) {
        let errors = parser.crc_errors;
        let frames = parser.feed(data);
        let any = !frames.is_empty();
        for frame in frames {
            let _ = self.events.send(LinkEvent::Frame(frame));
        }
        if parser.crc_errors != errors {
            self.emit(LinkEvent::CrcErrors(parser.crc_errors));
        } else if any {
            (self.wake)();
        }
    }

    async fn run(&mut self, mut device: UsbManager<Open>) -> Result<(), UsbError> {
        self.emit(LinkEvent::Opened(device.description().to_owned()));
        let mut parser = FrameParser::default();
        loop {
            tokio::select! {
                // Commands first: a stop must not wait behind status frames.
                biased;
                command = self.commands.recv() => {
                    let Some(command) = command else { return Ok(()) };
                    tokio::time::timeout(WRITE_TIMEOUT, device.send(&command.encode()))
                        .await
                        .map_err(|_| std::io::Error::other("device does not accept data"))??;
                }
                data = device.read() => self.receive(&mut parser, &data?),
            }
        }
    }

    async fn simulate(&mut self) -> Result<(), UsbError> {
        self.emit(LinkEvent::Opened("simulated arm, no hardware involved".into()));
        let mut arm = SimulatedArm::default();
        let mut parser = FrameParser::default();
        let mut timer = tokio::time::interval(SIM_TICK);
        let mut last = tokio::time::Instant::now();
        loop {
            tokio::select! {
                biased;
                command = self.commands.recv() => {
                    let Some(command) = command else { return Ok(()) };
                    arm.write(&command.encode());
                }
                now = timer.tick() => {
                    let dt = (now - last).as_secs_f64().min(0.1);
                    last = now;
                    self.receive(&mut parser, &arm.tick(dt));
                }
            }
        }
    }
}

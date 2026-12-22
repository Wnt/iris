//! A backend that plays into a WAV file in real time.
//!
//! A thread stands in for the sound card: every [`FileBackend::period`] it
//! takes the frames that are due by the host's clock and appends them to
//! the file. A stream behaves exactly as it would on a card at that rate
//! and period, underruns included, which makes this the backend for
//! machines with no sound and for tests that have to hear the result.
//!
//! On Linux the path may name a FIFO: whatever reads it gets the bare
//! 16-bit samples, with no header, as they are played. Samples nobody
//! reads are dropped: a full pipe never holds the stream up.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crate::Error;
use crate::backend::{Backend, OutputRequest, Render, RenderInfo, StreamHandle};
use crate::format::DeviceFormat;
#[cfg(target_os = "linux")]
use crate::format::Sample;
use crate::wav::WavWriter;

pub struct FileBackend {
    path: PathBuf,
    rate: u32,
    period: Duration,
    /// One stream at a time: a second one would overwrite the first's file.
    busy: Arc<AtomicBool>,
}

impl FileBackend {
    /// Play into `path` at 48 kHz in 5 ms periods.
    pub fn new(path: impl Into<PathBuf>) -> Self {
        Self { path: path.into(), rate: 48000, period: Duration::from_millis(5), busy: Arc::new(AtomicBool::new(false)) }
    }

    /// The file's rate.
    pub fn rate(mut self, rate: u32) -> Self {
        self.rate = rate;
        self
    }

    /// How often the "card" takes frames.
    pub fn period(mut self, period: Duration) -> Self {
        self.period = period;
        self
    }

    pub fn path(&self) -> &Path { &self.path }
}

/// The longest stretch played at once. The "card" owes no more after the
/// process stood still (stopped by a signal, a suspended host): hours of
/// silence would be made in memory in one piece.
const MAX_CATCH_UP: Duration = Duration::from_millis(200);

/// Where the card plays into.
enum Sink {
    Wav(WavWriter),
    #[cfg(target_os = "linux")]
    Fifo(std::fs::File),
}

impl Sink {
    fn open(path: &Path, format: DeviceFormat) -> std::io::Result<Self> {
        #[cfg(target_os = "linux")]
        {
            use std::os::unix::fs::{FileTypeExt, OpenOptionsExt};
            const O_NONBLOCK: i32 = 0o4000;
            if std::fs::metadata(path).is_ok_and(|m| m.file_type().is_fifo()) {
                // Reading too, so that opening needs no reader and the last
                // reader's leaving raises no SIGPIPE.
                return std::fs::File::options().read(true).write(true).custom_flags(O_NONBLOCK).open(path).map(Self::Fifo);
            }
        }
        WavWriter::create(path, format.rate, format.channels).map(Self::Wav)
    }

    fn append(&mut self, samples: &[f32]) -> std::io::Result<()> {
        match self {
            Self::Wav(wav) => wav.append(samples),
            #[cfg(target_os = "linux")]
            Self::Fifo(pipe) => {
                use std::io::Write;
                // PIPE_BUF: a write of at most this many bytes is taken
                // whole or not at all, so a full pipe never splits a frame.
                for block in samples.chunks(4096 / 2) {
                    let bytes: Vec<u8> = block.iter().flat_map(|&s| i16::from_f32(s).to_le_bytes()).collect();
                    match pipe.write(&bytes) {
                        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                        Err(e) if e.kind() != std::io::ErrorKind::Interrupted => return Err(e),
                        _ => {}
                    }
                }
                Ok(())
            }
        }
    }
}

struct FileStream {
    path: PathBuf,
    stop: Arc<AtomicBool>,
    busy: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl StreamHandle for FileStream {
    fn device(&self) -> String { format!("file {}", self.path.display()) }
}

impl Drop for FileStream {
    fn drop(&mut self) {
        self.stop.store(true, Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        self.busy.store(false, Relaxed);
    }
}

impl Backend for FileBackend {
    fn name(&self) -> &'static str { "file" }

    fn open_output(&self, request: &OutputRequest, mut render: Box<dyn Render>) -> Result<Box<dyn StreamHandle>, Error> {
        if self.busy.swap(true, Relaxed) {
            return Err(Error::Backend { backend: "file", message: format!("{} is already being played into", self.path.display()) });
        }
        let format = DeviceFormat { rate: self.rate, channels: request.channels };
        let spawned = Sink::open(&self.path, format).map_err(Error::from).and_then(|mut sink| {
            let stop = Arc::new(AtomicBool::new(false));
            let (stop_t, period) = (stop.clone(), self.period);
            let thread = std::thread::Builder::new().name("iris-audio file".into()).spawn(move || {
                render.configure(format);
                let start = Instant::now();
                let mut played = 0u64;
                let mut buf = Vec::new();
                while !stop_t.load(Relaxed) {
                    std::thread::sleep(period);
                    let due = (start.elapsed().as_nanos() * u128::from(format.rate) / 1_000_000_000) as u64;
                    let limit = (MAX_CATCH_UP.as_nanos() * u128::from(format.rate) / 1_000_000_000) as u64;
                    played = played.max(due.saturating_sub(limit));
                    buf.clear();
                    buf.resize((due - played) as usize * format.channels, 0.0);
                    render.render(&mut buf, &RenderInfo { device_delay: Some(Duration::ZERO), device_underruns: 0 });
                    played = due;
                    // A full disk ends the stream; the guest sees a device
                    // that stopped taking frames.
                    if sink.append(&buf).is_err() {
                        return;
                    }
                }
            })?;
            Ok((stop, thread))
        });
        match spawned {
            Ok((stop, thread)) => {
                Ok(Box::new(FileStream { path: self.path.clone(), stop, busy: self.busy.clone(), thread: Some(thread) }))
            }
            Err(e) => {
                self.busy.store(false, Relaxed);
                Err(e)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::resample::tests::rms;
    use crate::wav::tests::Temp;
    use crate::{Audio, OutputConfig};

    #[test]
    fn a_tone_trickled_in_real_time_arrives_whole() {
        let tmp = Temp::new("file-backend.wav");
        let audio = Audio::with_backend(Arc::new(FileBackend::new(&tmp.0)));
        let cfg = OutputConfig { rate: 22050, prebuffer: Duration::from_millis(20), ..Default::default() };
        let mut out = audio.open_output(cfg).unwrap();
        assert!(out.device().unwrap().starts_with("file "));

        // A guest that writes what is due every millisecond or so.
        let start = Instant::now();
        let (mut written, mut phase) = (0u64, 0.0f64);
        while start.elapsed() < Duration::from_millis(1500) {
            let due = (start.elapsed().as_secs_f64() * 22050.0) as u64;
            let block: Vec<f32> = (written..due)
                .flat_map(|_| {
                    phase += 2.0 * std::f64::consts::PI * 440.0 / 22050.0;
                    let v = (phase.sin() * 0.5) as f32;
                    [v, v]
                })
                .collect();
            out.write(&block);
            written = due;
            std::thread::sleep(Duration::from_millis(1));
        }
        let stats = out.stats();
        drop(out);

        assert_eq!(stats.device, Some(DeviceFormat { rate: 48000, channels: 2 }));
        let (rate, channels, pcm) = crate::wav::read(&tmp.0).unwrap();
        assert_eq!((rate, channels), (48000, 2));
        // About a second and a half of file, by the host's clock.
        let frames = pcm.len() / 2;
        assert!((60000..=84000).contains(&frames), "{frames} frames");
        // A loaded test machine may stall the writer; only a clean run
        // says anything about the tone.
        if stats.underruns == 0 {
            let left: Vec<f32> = pcm.chunks(2).skip(9600).take(48000).map(|f| f32::from(f[0]) / 32768.0).collect();
            let tone = rms(&left) * std::f64::consts::SQRT_2;
            assert!((tone - 0.5).abs() < 0.02, "tone level {tone}");
        }
    }

    #[test]
    fn a_second_stream_on_the_same_file_is_refused_until_the_first_ends() {
        let tmp = Temp::new("file-busy.wav");
        let audio = Audio::with_backend(Arc::new(FileBackend::new(&tmp.0)));
        let first = audio.open_output(OutputConfig::default()).unwrap();
        assert!(audio.open_output(OutputConfig::default()).is_err());
        drop(first);
        assert!(audio.open_output(OutputConfig::default()).is_ok());
    }

    #[test]
    fn an_unwritable_file_opens_no_stream() {
        let audio = Audio::with_backend(Arc::new(FileBackend::new("/nonexistent-dir/out.wav")));
        assert!(audio.open_output(OutputConfig::default()).is_err());
        // And the failure does not leave the backend marked busy.
        assert!(matches!(audio.open_output(OutputConfig::default()), Err(Error::Io(_))));
    }

    /// A pipe gets bare samples, and one nobody reads does not stop the stream.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_fifo_gets_bare_samples_and_never_blocks() {
        use std::io::Read;
        use std::os::unix::fs::OpenOptionsExt;
        let tmp = Temp::new("file-backend.fifo");
        assert!(std::process::Command::new("mkfifo").arg(&tmp.0).status().unwrap().success());
        let format = DeviceFormat { rate: 48000, channels: 2 };
        let mut sink = Sink::open(&tmp.0, format).unwrap();
        assert!(matches!(sink, Sink::Fifo(_)));
        // Far more than a pipe holds.
        for _ in 0..200 {
            sink.append(&[0.5, -0.5].repeat(2400)).unwrap();
        }
        let mut pipe = std::fs::File::options().read(true).custom_flags(0o4000).open(&tmp.0).unwrap();
        let (mut got, mut buf) = (Vec::new(), [0u8; 65536]);
        while let Ok(n) = pipe.read(&mut buf) {
            if n == 0 { break; }
            got.extend_from_slice(&buf[..n]);
        }
        assert!(got.len() >= 4096 && got.len() % 4 == 0, "{} bytes", got.len());
        let frame: Vec<u8> = [0.5f32, -0.5].iter().flat_map(|&s| i16::from_f32(s).to_le_bytes()).collect();
        assert!(got.chunks(4).all(|f| f == frame));
    }
}

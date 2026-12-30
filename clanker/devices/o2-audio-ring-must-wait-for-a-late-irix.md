# The O2's output ring must wait for a late IRIX tick, not play silence

**Symptom.** On a busy host, `mediaplayer` on the O2 waits a little longer at
each Play (1.7, 3.3, 3.9, 4.3 s), then the picture jumps by as much while the
sound starts at the beginning. The guest is 95 % idle meanwhile. On a fast,
quiet host the wait is a constant 0.4 s. `audio status` shows `dry` growing by
as many frames as the wait does.

**Cause.** IRIX's 1 ms tick writes about 12 frames ahead of the read pointer it
reads. When the host schedules the tick or the pump a few milliseconds late,
the ring empties. Two things then went wrong:

- The channel played silence. The MSC counts it (spec 3.4: "even when the ring
  buffers are full or empty"), IRIX's count of written frames does not, and
  each gap moves the audio library's idea of "now" further off, for as long as
  the channel runs.
- `MaceAudio::active` was false for an empty ring, so the pump slowed from
  100 us to 2 ms. The writer, 12 frames ahead of a pointer that moved every
  2 ms, could not catch up, and the gap grew.

**Rule.** An empty output ring keeps up to 50 ms of frames due for its writer
(`late_limit`), and the pump stays at 100 us meanwhile. The MSC/UST pair is
stamped with the time the last frame was due, so it stays on the line. Only
what exceeds the wait plays as silence; a writer that stays away gets it all.

**Reproduce on a fast host.** SIGSTOP the emulator for 5 ms in every 100 ms
while playing a movie several times: `dry` must not move.

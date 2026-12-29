# The time a stopped process misses is left out of the machine clock

**Rule.** `iris_base::clock::Clock` reads `platform::get_awake_ticks`: host
time less the time the whole process was stopped (SIGSTOP). A thread beats
every 250 ms; when a reading finds the last beat over 3 s old, the gap less
two beats is taken out, once.

**Symptom.** An Octane stopped for 3.5 h and continued: the desktop drew, but
the pointer followed nothing for most of a minute. IRIX logs "CPU 0 hasn't
seen a scheduler clock interrupt in 12487 seconds".

**Cause.** HEART's counter jumped by the whole stop, and IRIX works through
the clock ticks it missed one by one. Not a missed Compare: a jump of Count
alone (`Instant`) does nothing to the Octane.

First still pointer target reached after a clock jump, Octane, Apple M5:

| jump | before | after |
|---|---|---|
| 60 s | 1.6 s | 1.6 s |
| 3600 s | 2.7 s | 1.5 s |
| 12487 s | 11.6 s | 1.5 s |
| 250000 s | | 1.5 s |

**Side effect.** The guest's time of day falls behind by the stops.
`get_host_ticks` itself still counts them.

# Stopping the SEEQ must end its enet thread

Status: rule (2026-12-29). Fix: `Seeq8003::stop` in `src/dev/seeq8003.rs`.

**Symptom.** After a snapshot restore an Indy with IRIX 6.5 loses 35 to 75 % of
the packets it sends (`ping` to the LAN), until the machine is stopped again. It
depends on the run: other restores of the same snapshot lose nothing. No
error counter moves: the guest's `netstat -i` and the channel's `reads` in
`pdma status` count every frame, `net status` ("frames to the peer") only some.

**Cause.** `stop` cleared `running` and did not wait. The enet thread sleeps up to
50 ms on an idle network before it looks at the flag. A restore stops and
starts the devices within that time, so the old thread found the flag set
again and stayed. Both threads read the one TX channel; what the old one took
went to the ring of a backend that had ended.

Seen in a process that lost packets: `sample` (macOS) showed two `seeq-enet`
threads. On Linux: `cat /proc/PID/task/*/comm | grep -c seeq-enet`.

**Rule / fix.** `stop` wakes the thread and joins it, with no lock held. A thread
whose life is a shared flag must be joined before the flag can be set again.

**Do not measure this with `ping` alone.** IRIX 6.5's `ping` can lose replies the
kernel has received (`netstat -s -p icmp` counts them all) when they come within
a fraction of a millisecond; UDP and TCP are not affected. Compare the counters above.

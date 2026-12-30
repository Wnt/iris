# A context switch's last FIN2 must not answer the next switch

Status: rule, 2026-12-30 (IRIX 4.0.5H, Indigo2 XZ, `/usr/demos/bin/fractal`).

**Symptom.** `fractal` (three GL windows of one process) draws its landscape
into the control panel's rectangle after some seconds; the landscape window
stands still while the program goes on answering the mouse.

**Cause.** Gr2PcxSwap ends with token 0x1E0 (or 0x1E6), which raises FIN2 like
the save and restore before it, but the kernel does not wait for it. Normally
the HQ2 executes it long before the next switch. When the next switch comes
within ~250 us the order is: 0x1E0 queued, FIN2 acked (0x6A04C = 0),
GE_HQMSAV queued, 0x1E0 executed and FIN2 raised, FIN2 seen by the kernel.
The kernel then reads the outgoing context from shram 0x303 before GE_HQMSAV
has published it, takes the owner of the switch before, and saves the live
state into the wrong context's buffer. From then on both windows restore the
same image. Seen in a `gr2 trace FILE hq,cpu`: the image words 35 to 38 (window
origin and size) of one context turn into the other's.

**Rule.** A FIN2 answers only commands queued after the last ack.
`fin2_unwaited` counts queued 0x1E0 / 0x1E6 and hides FIN2 while there are any;
each carries the ack count of its push, and the HQ2 withdraws its FIN2 if the
kernel has acked since. Same family as `fin3-must-track-pending-finish.md`.
Test: `unwaited_fin2_does_not_answer_the_next_command`.

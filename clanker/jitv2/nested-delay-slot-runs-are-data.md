# A run of branches in each other's delay slots is data: do not compile it

**Rule.** `analyzer::visit` declines a branch whose delay slot starts a chain
of more than `MAX_NESTED_SLOTS` (1) further branches. The interpreter runs it.

**Symptom.** On an Octane after 7 to 10 rounds of work and snapshot restores,
memory jumped by 1.5 to 2.5 GB, `j2` compile counts froze and the guest slowed
to the interpreter. A sample showed `jitv2-compile-0` in Cranelift's
`regalloc2::ion::merge`.

**Cause.** Entry points outlive a page's contents: memory that held code is
reused for data, and the entries are compiled again over the new bytes. A
bitmap filled with `0x10101010` or `0x50505050` reads as `BEQ`/`BEQL`, each in
the delay slot of the one before. Every head inlines its whole slot chain, so
n such words cost n² slots; the `max_instrs` budget counts heads only.

Whole page of `0x50505050`, one compile, Apple M5, before the limit:

| entries | time | code |
|---|---|---|
| 64 | 19 s | 12 MB |
| 512 | 55 s (process peak 5.8 GB) | 23 MB |

**Why declined and not deferred.** `emit_branch_or_jump` and `emit_regjump`
ask `is_inlinable(slot)`, not `has_inline_slot`. A deferred slot that was also
walked as a head would be inlined after all.

**Tools.** `zz_corpus_page_times` compiles every page of
`IRIS_JIT_CORPUS_DIR` the way the pool does and prints those over 200 ms. A
`j2 corpus` capture does not show pages whose bytes have changed since.

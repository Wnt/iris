# A DMA image's rows run the way its raster box does

Status: fixed 2026-12-30.

Symptom: mediaplayer's movies were upside down on the Fuel (V12).

Traced on IRIX 6.5.30, mediaplayer playing sampleQT.mov (200x160, two tiles):
box `0xcf80a92f` (34, 0)-(96, 160), then `GL_BEGIN 0xa`, then DMA `0xe01` with
header `30000010 00000022 50 00a0003e 80035000 128 f8 7a01016c`. The box runs
downward, as glPixelZoom(1, -1) gives. An ordinary burst image's box runs
upward (`9,62`-`94,27`).

Rule: the box names the first and the last source row for a DMA image as for a
burst. Nothing in the header was needed for the direction. The box comes
*before* the BEGIN here and *after* it for a burst, and the model clears its
cursor at BEGIN, so the DMA path reads the box words, which BEGIN keeps.

When the box is not the size of the DMA image (one box over several DMAs), the
older rule stands: rows upward, except the one header taken for dmplay's.

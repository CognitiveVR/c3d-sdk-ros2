# H.264 fixtures

Tiny libx264 streams for the access-unit inspector (`test_h264_inspect.cpp`), the H.264 input's
gate (`test_h264_input.cpp`) and the stream sampler (`test_h264_stream_sampler.cpp`), plus the ROS
capture and doctor tests that read the same files. Raw Annex B elementary streams, a few KB each.

All were made with Homebrew's ffmpeg 8.1 and libx264 core 165 r3222 on macOS (arm64). libx264 is
deterministic, so the commands below give the same bytes again on that build: every file here
was regenerated with them and compared equal (2026-12-08). Another x264 build may differ in the
bytes, not in what the tests check.

The common parts:

```sh
FF="ffmpeg -hide_banner -loglevel error -y"
SRC="-f lavfi -i testsrc=size=64x48:rate=30"
FAST="-pix_fmt yuv420p -c:v libx264 -preset veryfast -bf 0 -sc_threshold 0 -threads 1"
```

## The first five (reconstructed: the commands were not recorded when they were added)

| File | What it holds | Command |
|---|---|---|
| `gop5_64x48.h264` | 12 frames, High, GOP 5 (IDRs at 0, 5, 10), SPS and PPS on every IDR, no AUD | `$FF $SRC -frames:v 12 $FAST -g 5 -keyint_min 3 -f h264 gop5_64x48.h264` |
| `bframes_64x48.h264` | 12 frames, High, 2 B-frames, GOP 6 | `$FF $SRC -frames:v 12 -pix_fmt yuv420p -c:v libx264 -preset veryfast -bf 2 -b_strategy 0 -g 6 -keyint_min 4 -sc_threshold 0 -threads 1 -f h264 bframes_64x48.h264` |
| `cqm_64x48.h264` | 3 frames, High, scaling matrices in the SPS (cqm=jvt) | `$FF $SRC -frames:v 3 $FAST -g 3 -x264-params cqm=jvt -f h264 cqm_64x48.h264` |
| `baseline_64x48.h264` | 3 frames, x264's "baseline", which is Constrained Baseline (constraint_set1), level 1.0 | `$FF $SRC -frames:v 3 -pix_fmt yuv420p -c:v libx264 -profile:v baseline -g 3 -threads 1 -f h264 baseline_64x48.h264` |
| `crop_1920x1080.h264` | 2 IDR frames of flat gray, High, coded 1088 rows and cropped to 1080 | `$FF -f lavfi -i color=gray:size=1920x1080:rate=30 -pix_fmt yuv420p -c:v libx264 -frames:v 2 -preset veryfast -bf 0 -g 1 -sc_threshold 0 -f h264 crop_1920x1080.h264` |

`crop_1920x1080.h264` was made without `-threads 1`; it reproduced all the same.

## Added for the H.264 input's contract

| File | What it holds | Command |
|---|---|---|
| `gop10_64x48.h264` | 30 frames, High, GOP 10 (IDRs at 0, 10, 20), SPS and PPS on every IDR, no AUD: room for runs of lost frames inside a GOP | `$FF $SRC -frames:v 30 $FAST -g 10 -keyint_min 10 -f h264 gop10_64x48.h264` |
| `headers_once_64x48.h264` | 12 frames, GOP 5, SPS and PPS on the first IDR only: the IDRs at 5 and 10 carry none | see below |
| `high10_64x48.h264` | 3 frames, High 10 (profile_idc 110), 10-bit 4:2:0: refused | `$FF $SRC -frames:v 3 -pix_fmt yuv420p10le -c:v libx264 -preset veryfast -bf 0 -sc_threshold 0 -threads 1 -g 3 -profile:v high10 -f h264 high10_64x48.h264` |
| `yuv422_64x48.h264` | 3 frames, High 4:2:2 (profile_idc 122), 8-bit 4:2:2: refused | `$FF $SRC -frames:v 3 -pix_fmt yuv422p -c:v libx264 -preset veryfast -bf 0 -sc_threshold 0 -threads 1 -g 3 -profile:v high422 -f h264 yuv422_64x48.h264` |
| `level52_64x48.h264` | 3 frames, High, level_idc 52 (level 5.2): refused for the level alone | `$FF $SRC -frames:v 3 $FAST -g 3 -level 5.2 -f h264 level52_64x48.h264` |
| `main_64x48.h264` | 3 frames, Main (profile_idc 77): taken | `$FF $SRC -frames:v 3 $FAST -g 3 -profile:v main -f h264 main_64x48.h264` |
| `size_change_64x48_96x64.h264` | 5 frames at 64x48, then 5 at 96x64, each part opening on its own IDR with its own SPS and PPS | see below |
| `gop5_1280x720.h264` | 6 frames of flat gray, High, 1280x720, GOP 5 (IDRs at 0 and 5), SPS and PPS on every IDR: an HD stream with P frames (the stream sampler's and doctor's tests) | `$FF -f lavfi -i color=gray:size=1280x720:rate=30 -frames:v 6 $FAST -g 5 -keyint_min 3 -f h264 gop5_1280x720.h264` |
| `portrait_720x1280.h264` | 2 IDR frames of flat gray, High, 720 wide and 1280 high: HD by its longer side (the stream sampler's test) | `$FF -f lavfi -i color=gray:size=720x1280:rate=30 -pix_fmt yuv420p -c:v libx264 -frames:v 2 -preset veryfast -bf 0 -g 1 -sc_threshold 0 -threads 1 -f h264 portrait_720x1280.h264` |

`headers_once_64x48.h264` is two encodes of the same source, concatenated: frames 0 to 4 with the
headers, then frames 5 to 11 with `repeat-headers=0`, which writes no SPS or PPS at all. Both
encodes have the same settings, so their SPS and PPS are byte-identical (checked), and ffmpeg
decodes all 12 frames of the result.

```sh
$FF $SRC -frames:v 5 $FAST -g 5 -keyint_min 3 -f h264 a.h264
$FF $SRC -vf trim=start_frame=5 -frames:v 7 $FAST -g 5 -keyint_min 3 -x264-params repeat-headers=0 -f h264 b.h264
cat a.h264 b.h264 > headers_once_64x48.h264
```

`size_change_64x48_96x64.h264`:

```sh
$FF $SRC -frames:v 5 $FAST -g 5 -f h264 a.h264
$FF -f lavfi -i testsrc=size=96x64:rate=30 -frames:v 5 $FAST -g 5 -f h264 b.h264
cat a.h264 b.h264 > size_change_64x48_96x64.h264
```

Plain Baseline (profile_idc 66 without constraint_set1) has no fixture: libx264 always sets
constraint_set1 for its baseline profile. The test clears the flag on a parsed SPS instead.

# Test videos

Three videos of the physical robot were recorded by the student project team on 16 July 2026. They are **not stored in git** because of their size. Attach them to the GitHub Release (or the Zenodo record) instead.

| Release file | Original file name | Size | Content (from the title) |
|---|---|---|---|
| `delta_pick_and_place.mp4` | `Pick & place.mp4` | 22.5 MB | Pick-and-place cycle on the real robot |
| `delta_software_control.mp4` | `Điều khiển robot bằng phần mềm.mp4` ("Controlling the robot from software") | 56.0 MB | Robot driven from the PC control software |
| `delta_z_axis_error_test.mp4` | `kiểm tra sai số trục Z.mp4` ("Z-axis error test") | 526.0 MB | Z-axis positioning error test |

Notes

- The videos predate firmware R2 (8 October 2026). The software-control video most likely shows the legacy MATLAB GUI with the R1 firmware, which is not compatible with R2 (see `MANUAL.md` §7). Say so when you link the videos from the paper or the README.
- Check that everyone who appears in the videos agrees to their publication.
- The Z-axis video is too large for a comfortable download. Consider re-encoding it before upload, for example `ffmpeg -i delta_z_axis_error_test.mp4 -vf scale=-2:720 -c:v libx264 -crf 28 -preset slow -an delta_z_axis_error_test_720p.mp4` (drop `-an` to keep the sound).

## Collecting the files

On the machine that holds the original project folder:

```bash
python tools/assemble_release.py --src "<path to the original project folder>" --dest . --with-videos
```

The files are copied to `release_assets/videos/` (ignored by git) and listed with their SHA-256 in `release_assets_SHA256SUMS.txt`. Upload them as assets of the GitHub Release, then add the links to the table above.

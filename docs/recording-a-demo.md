# Recording a demo video

## 1. Camera views that switch by themselves

`tools/cam.sh` moves the Gazebo camera (`front`, `side`, `high`, `back`, `top`, `free`).
`tools/auto_cam.py` listens to the mission's progress topic, `/cleaning/state`, and switches views by phase:

| Phase | View |
|---|---|
| Mapping | top |
| Driving between furniture | high |
| Wiping a table | side |
| Floor cleaning | high |
| Done | top |

```bash
cp tools/cam.sh tools/auto_cam.py ~/ && chmod +x ~/cam.sh
# after starting the simulation, in another terminal (ROS sourced, same IGN_IP):
python3 ~/auto_cam.py
```

## 2. Screen recording

Put Gazebo on the left half of the screen and RViz on the right. On a Jetson, use the hardware
encoder, which leaves the CPU free:

```bash
gst-launch-1.0 -e ximagesrc use-damage=0 ! video/x-raw,framerate=10/1 ! videoconvert ! \
  nvvidconv ! 'video/x-raw(memory:NVMM),format=NV12' ! nvv4l2h264enc bitrate=6000000 ! \
  h264parse ! qtmux ! filesink location=showcase_raw.mp4
```

Elsewhere, use `ffmpeg -f x11grab -framerate 10 -video_size 1920x1080 -i :0.0 -c:v libx264 -preset ultrafast -crf 26 raw.mp4`,
or Ubuntu's built-in screen recorder. A full run takes a few hours of simulation, which at 10 fps
is about 2-3 GB per hour, so record to a drive with room.

## 3. Editing it into a showcase

`tools/showcase_video/render.sh` turns the recording into a captioned video of about 2 minutes:
title card, each phase sped up (with the speed shown on screen), 4x close-ups of wiping, and an end card.

```bash
cd tools/showcase_video
./render.sh /path/to/recording.webm          # needs ffmpeg; works in Git Bash on Windows too
```

It produces:
- `showcase_1080p.mp4`
- `showcase_github.mp4`: under 10 MB, so it can be dragged into a GitHub README or issue
- `showcase_teaser.gif`

The section times in `SEGMENTS` match the run it was made for. For a new recording, find the phase
boundaries first:

```bash
ffmpeg -i rec.webm -vf "fps=1/180,scale=480:-2" frames/%03d.png
```

Then edit the list. Captions and cards come from `make_cards.py` (`pip install cairocffi`, Inter font).

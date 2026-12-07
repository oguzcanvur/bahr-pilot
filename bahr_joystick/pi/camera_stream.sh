#!/bin/sh
# BAHR kamera yayini: Logitech C270 -> H.264 -> TCP 5600 (arayuzdeki kamera paneli baglanir).
#
# C270 720p30'u sadece MJPEG verir. Pi'nin donanim JPEG cozucusu (v4l2jpegdec) bu kameranin
# karelerinin cogunu cozemiyor (150 karenin 4'u, o da siyah), o yuzden JPEG yazilimla (jpegdec)
# cozulur; H.264 kodlama donanimdadir (v4l2h264enc). Olculen: ~1500 kbit/s, bir cekirdegin ~%27'si.
#
#   ./camera_stream.sh                 # 1280x720, 30 fps, 1.5 Mbit
#   BITRATE=800000 FPS=15 ./camera_stream.sh
DEV=${DEV:-/dev/video0}
W=${W:-1280}
H=${H:-720}
FPS=${FPS:-30}
BITRATE=${BITRATE:-1500000}
PORT=${PORT:-5600}

exec gst-launch-1.0 -q \
  v4l2src device="$DEV" do-timestamp=true \
  ! "image/jpeg,width=$W,height=$H,framerate=$FPS/1" \
  ! jpegdec \
  ! v4l2convert ! "video/x-raw,format=I420" \
  ! v4l2h264enc extra-controls="controls,video_bitrate=$BITRATE,h264_i_frame_period=$FPS,repeat_sequence_header=1" \
  ! "video/x-h264,level=(string)4" \
  ! h264parse config-interval=-1 \
  ! queue max-size-buffers=2 leaky=downstream \
  ! tcpserversink host=0.0.0.0 port="$PORT" sync=false

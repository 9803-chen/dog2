#!/bin/bash
set -e
if [ -z "${DISPLAY:-}" ]; then
  echo 'No forwarded display. Open NX GUI Terminal on the RK3588 desktop first.' >&2
  exit 2
fi
if [ "$#" -eq 0 ]; then
  echo 'Usage: nx-gui <program> [arguments...]' >&2
  exit 2
fi
export LD_PRELOAD="$HOME/.local/lib/nx-gui/libnx_headless_randr.so${LD_PRELOAD:+:$LD_PRELOAD}"
export QT_X11_NO_MITSHM=1
export QT_QPA_PLATFORM=xcb
if [ "${NX_VGL_JPEG:-0}" = 1 ] && [ "${VGL_CLIENT:-}" = localhost ] && [[ "${VGL_PORT:-}" =~ ^[0-9]+$ ]]; then
    exec /opt/VirtualGL/bin/vglrun -d egl0 -c jpeg -q "${NX_VGL_QUALITY:-80}" -fps "${NX_VGL_FPS:-30}" "$@"
fi
exec /opt/VirtualGL/bin/vglrun -d egl0 -c proxy -fps "${NX_VGL_FPS:-30}" "$@"

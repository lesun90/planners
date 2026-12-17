# The image of ./le media (scripts/media/): headless Chromium drives the viewer,
# ffmpeg writes the MP4s, Pillow and the Noto fonts make the GIFs. Kept apart
# from le_planners:dev, which needs none of them.
FROM debian:12.15-slim
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        chromium ffmpeg python3 python3-pil fonts-noto-core \
    && rm -rf /var/lib/apt/lists/*

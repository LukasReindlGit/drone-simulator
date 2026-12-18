# Node (the same pinned image as scripts/node.sh) plus Debian's Chromium, for the headless-browser
# test of the web app (scripts/web-e2e.sh). Nothing else: the repository is mounted at run time.
FROM node:22-slim@sha256:be979e5523c76fa4d5ca4ebd3099078f220aa47ec39c48ad5b5df9314debd6eb

RUN apt-get update \
 && apt-get install -y --no-install-recommends chromium fonts-liberation \
 && rm -rf /var/lib/apt/lists/*

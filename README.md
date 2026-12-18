# Drone Simulator

Design small drones, RC planes and hybrids, fly them virtually with a real open-source flight controller, and only then 3D print them.

**Status:** early development. You can fly the example tailsitter (a long body with an X-shaped main wing and a smaller X of four motor arms at the tail, see [the airframe concept](docs/10-airframe-concept.md)) on a little map in the browser, with the keyboard or a gamepad, controlled by real ArduPilot firmware (see [Fly it](#fly-it)). There is no builder UI yet.

## Fly it

Only Docker is needed. One command builds everything, starts ArduPilot SITL and the simulator, and prints the URL:

```bash
scripts/fly.sh                 # then open http://127.0.0.1:8765/
scripts/fly.sh --port 9000     # another port
```

The first start compiles ArduPilot into a Docker image, which takes 10 to 20 minutes; later starts take about a minute. It also bakes the example's aerodynamics with XFOIL and AVL (a few minutes to build their image the first time, about 20 s per bake, and nothing when the aircraft has not changed); the HUD shows which bake is flown. The page is served on `127.0.0.1` only. `Ctrl-C` stops everything. To reach it from a phone over the internet, see [remote mode](#flying-from-a-phone-over-the-internet).

**On a server.** The page is not reachable from the network. Forward the port over SSH from your own computer, then open `http://127.0.0.1:8765/` there:

```bash
ssh -N -L 8765:127.0.0.1:8765 you@example.com
```

**Flying, beginner mode (the default).** Wait until the page says *Ready*, then press **Take off** (key `T`). It starts the motors, climbs to about 3 m and holds there. `W` / `S` go up and down (let go and it holds its height), `A` / `D` turn, the arrow keys move it, and **Land** (`L`) brings it down gently. On a phone the same buttons are on the screen, the left stick goes up and down and turns, the right stick moves. `C` changes the view, `R` starts over on the pad.

**Fly like a plane.** In the hover, press **Fly like a plane** (key `F`). The aircraft climbs to a safe height, tips over and flies forward: the arrow keys steer (left and right) and dive or climb (up and down), `W` / `S` speed up and slow down. **Hover** (`H`) brings it back; **Land** (`L`) first returns to hover, then lands.

**Flying, advanced controls.** The *Advanced controls* switch (remembered) shows the full pilot panel and these keys:

| Key | What it does |
|---|---|
| `Enter` / `Backspace` | arm / disarm |
| `W` / `S` | throttle up / down; it stays where you leave it |
| `Space` | throttle to the centre line: hold the height |
| `A` / `D` | yaw left / right |
| `↑` / `↓` | pitch forward / back |
| `←` / `→` | roll left / right |
| `1` / `2` / `3` | flight mode QHOVER / QLOITER (holds its position) / QLAND (lands by itself) |
| `C` | camera: chase, pilot on the ground, from above |
| `R` | reset: back on the pad with a fresh flight controller (also after a crash) |

A first flight: wait until the hint at the bottom says *Ready* (the flight controller needs its GPS fix, which the simulator fast-forwards), press `Enter`, hold `W` until the aircraft climbs, then `Space` to hold the height. Press `2` for QLOITER and use the arrows to fly around. To land, ease the throttle a little below the centre line with `S`, or press `3`. Touching down faster than 1.5 m/s counts as a crash; `R` puts you back on the pad.

A gamepad works too (it takes over when it is plugged in); the page shows its buttons next to the keys. On a phone, two on-screen sticks appear (turn it sideways).

### Flying from a phone over the internet

Remote mode puts a login in front of the simulator so it can sit behind a reverse proxy that terminates HTTPS. The simulator itself still listens on `127.0.0.1` only. Running the proxy and getting a certificate is up to you; the examples below use `example.com` and the path prefix `/sim/`.

What remote mode does:

- **One shared password**, read from a file (preferred) or the environment variable `DRONE_SIM_PASSWORD`, at least 12 characters. Without one the simulator refuses to start. Never put it in the repository.
- **A login page.** The password check takes the same time whatever you type. Each client address gets one attempt per second. After 5 wrong passwords that address is locked out for 30 s, then 60 s, 120 s and so on up to an hour per further failure. IPv6 addresses count per /64.
- **A signed session cookie** (`HttpOnly`, `Secure`, `SameSite=Strict`, 12 hours) and a *Log out* button. A login survives the restart that `R` does, but changing the password ends every login.
- **Every page, file and the WebSocket need the login**, and the WebSocket and the login form must come from the configured origin.
- **One pilot at a time.** SITL is heavy and shares the server with other apps. There is one shared password, so every login is the owner: a new login (a reload, another tab, another device) takes over the flight, and the older page says *"You were replaced"*. Without the password nobody connects.
- **Strict security headers** on every response: a Content-Security-Policy with no inline scripts or styles, `X-Frame-Options: DENY`, `nosniff`, `Referrer-Policy: same-origin`, cross-origin isolation headers, a `Permissions-Policy`, and HSTS.

1. Create the password file outside the repository, readable by you only:

   ```bash
   mkdir -p ~/.config/drone-sim
   (umask 077 && openssl rand -base64 24 > ~/.config/drone-sim/password)
   ```

2. Start the simulator in remote mode. `--origin` is the address the phone uses; `--trusted-proxy-header` names the header your proxy sets to the client's address, so the lockout counts per phone and not per proxy:

   ```bash
   scripts/fly.sh --remote --password-file ~/.config/drone-sim/password \
     --origin https://example.com --base-path /sim/ --trusted-proxy-header X-Forwarded-For
   ```

3. Point the proxy at `127.0.0.1:8765`. It must pass the path on unchanged (with `/sim/`), forward WebSocket upgrades, and **set** (not append to) `X-Forwarded-For`. The simulator uses that header's last entry. With nginx:

   ```nginx
   server {
       listen 443 ssl;
       server_name example.com;
       # ssl_certificate and ssl_certificate_key for example.com

       location /sim/ {
           proxy_pass http://127.0.0.1:8765;   # no path here: /sim/... is passed unchanged
           proxy_http_version 1.1;
           proxy_set_header Upgrade $http_upgrade;
           proxy_set_header Connection "upgrade";
           proxy_set_header Host $host;
           proxy_set_header X-Forwarded-For $remote_addr;
           proxy_read_timeout 1h;
       }
   }
   ```

   Or with Caddy, which gets the certificate itself and sets `X-Forwarded-For` to the client's address:

   ```caddyfile
   example.com {
       redir /sim /sim/ 308
       reverse_proxy /sim/* 127.0.0.1:8765
   }
   ```

4. On the phone, open `https://example.com/sim/` and log in.

   **Reverse proxy in Docker** (for example nginx-proxy): instead of step 3, let the simulator join the proxy's Docker network. Nothing is published on the host, and the proxy reaches container port 8080:

   ```bash
   scripts/fly.sh --remote --password-file ~/.config/drone-sim/password \
     --origin https://example.com --base-path /sim/ --trusted-proxy-header X-Forwarded-For \
     --proxy-network web --proxy-env VIRTUAL_HOST=example.com --proxy-env VIRTUAL_PATH=/sim/ \
     --proxy-env VIRTUAL_PORT=8080
   ```


Plain HTTP will not work: the browser keeps the session cookie only over HTTPS (or on `127.0.0.1` itself). Logouts are kept in the git-ignored `.cache/remote-revoked.json`, so a restart does not bring a logged-out cookie back. Lockouts are held in memory and end when the host restarts, which only a logged-in pilot can cause (with `R`). The host logs failed logins with the client address to the terminal.

## The idea in one minute

1. Build an aircraft in the browser from a parametric skeleton and real parts (motors, props, batteries, electronics).
2. Shape its skin in Blender, and sync it back.
3. Fly it with a gamepad, controlled by real ArduPilot firmware running in SITL.
4. Export skin, skeleton and mounting positions for printing.

The first aircraft is an **X-wing tailsitter**: four props, takes off like a quadcopter, tips over and cruises on its wings (similar in shape to the Helsing HX-2).

## Development

Only Docker is required: Node.js and pnpm run in a pinned container. Packages live in `packages/`.

```bash
scripts/check.sh                    # install, lint, typecheck, all tests (what CI runs)
scripts/check.sh packages/physics   # the same, but only the tests matching a selector
scripts/node.sh pnpm format         # format all files with Biome
scripts/node.sh pnpm <command>      # any other pnpm command
scripts/sitl-smoke.sh               # build the pinned ArduPlane SITL image and smoke-test it (CI job)
scripts/sitl-hover.sh               # closed-loop hover of the example tailsitter, with its aero bake, on real SITL (CI job)
scripts/sitl-session.sh             # the session on real SITL, SITL killed mid-flight (CI job)
scripts/fly-e2e.sh                  # fly.sh flown with key events in a headless browser (CI job)
scripts/fly-e2e.sh --remote         # the same in remote mode: login, one pilot, logout (CI job)
scripts/sitl.sh start --params FILE # run SITL with the JSON backend; see docker/sitl/README.md
```

The first SITL image build compiles ArduPilot and takes 10 to 20 minutes; later runs use Docker's cache.

## Documentation

- [Vision and scope](docs/01-vision.md)
- [The aircraft model: skeleton, skin, parts](docs/02-aircraft-model.md)
- [Simulation concept](docs/03-simulation.md)
- [Roadmap and the vertical slice](docs/04-roadmap.md)
- [Decision log](docs/05-decisions.md)
- [Open questions](docs/06-open-questions.md)
- [Software architecture](docs/07-architecture.md)
- [Aerodynamics and mass properties](docs/08-aerodynamics-and-mass.md)
- [Art direction](docs/09-art-direction.md)
- [Airframe concept](docs/10-airframe-concept.md)

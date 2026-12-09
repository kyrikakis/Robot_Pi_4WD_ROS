# rainbow-agent

Rainbow's agent on the Mac (design: [docs/brain.md](../docs/brain.md)): Whisper
for speech to text, Qwen3-VL with the robot's skills as tools, and later memory
and the link to the robot (rainbow_brain, port 8766). Without `--robot` it talks
to a simulated robot.

Needs a Mac with Apple Silicon (built for an M4 Max with 64 GB) and
[uv](https://docs.astral.sh/uv/).

## Install and remove

```
agent/install.sh      # ~21 GB, all into ~/.rainbow-agent
agent/uninstall.sh    # removes ~/.rainbow-agent (asks first: it holds the memory)
```

Everything goes into `~/.rainbow-agent` (or `$RAINBOW_AGENT_HOME`): llama.cpp's
server, the models, Python, the locked dependencies, uv's cache, data and logs.
The only thing outside it is the `rainbow-agent` command, linked into
`~/.local/bin` (on the PATH), which `uninstall.sh` removes too.
Every download is pinned and checked against its SHA-256; to update one,
change its pin in `install.sh` and rerun `rainbow-agent eval`.

## Use

```
rainbow-agent chat              # type to Rainbow (simulated robot)
rainbow-agent pair              # once: link token from the robot (SSH)
rainbow-agent chat --robot      # the real robot; it speaks the replies
rainbow-agent run               # for real: listens, answers, remembers
rainbow-agent service install   # `run` at login (launchd); uninstall, status
rainbow-agent transcribe a.wav  # Whisper, with timing
rainbow-agent eval              # score the model (eval/cases.yaml)
```

`chat` and `eval` start the model servers (llama-server on 127.0.0.1:8180,
embeddings on :8181) and stop them on exit; `rainbow-agent servers` keeps them
running. Their logs are in `~/.rainbow-agent/logs/`.

## The internet

Only on the turns that ask for it (the guards offer the tool then, never
otherwise): web search ("search for...", "look it up", or yes to "Shall I search
for it?"), the weather, and "play <song>" (YouTube, the best match, played on the
robot's speaker until "stop" or the wake word).

- Search: Brave Search API, key in `~/.rainbow-agent/data/brave_key` (or
  `$BRAVE_API_KEY`); safe search strict.
- Weather: Open-Meteo, no key; for the place in `~/.rainbow-agent/data/weather.yaml`
  (`place: Athens`, or `latitude:`/`longitude:`), else this Mac's time-zone city.
- Songs: yt-dlp, no key, with the agent's own Deno (`bin/deno`, pinned in
  `install.sh`) for YouTube's JavaScript challenges. YouTube changes often: when songs stop being found,
  update yt-dlp (the same `uv lock` with `--upgrade-package yt-dlp`, then `install.sh`).

## Develop

```
cd agent
~/.rainbow-agent/venv/bin/python -m pytest      # no models needed
~/.rainbow-agent/venv/bin/flake8
```

The code is installed editable: changes take effect without reinstalling. After
changing dependencies: lock against public PyPI only (a machine's own uv config or
index mirror must not end up in `uv.lock`):
`env -u UV_DEFAULT_INDEX -u PIP_INDEX_URL uv lock --no-config --default-index https://pypi.org/simple`,
then rerun `install.sh`.

# Sourced by prepare.sh and run.sh.
image=golang:1.27.5-bookworm
work="${RUNNER_TEMP:?}/private-work"
mods="${RUNNER_TEMP:?}/private-mods"
container_env=(
  --user "$(id -u):$(id -g)"
  -e HOME=/tmp
  -e GOCACHE=/tmp/gocache
  -e GOMODCACHE=/mods
  -e GOTOOLCHAIN=local
)

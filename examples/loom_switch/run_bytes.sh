#!/usr/bin/env bash
# Jigsaw on Loom: exact bytes on hardware (DESIGN.md U1, U5): loom_bytes --mem on rose, --probe on amy.
#   run_bytes.sh        env: IMG (card image), SETUP=1 (set the cards up even if Loom's driver is loaded), PORT
set -u
C=/scratch/harshanavkis/loom-proj/Coyote; SW=$C/examples/loom_switch/sw/build
IMG=${IMG:-/home/harshanavkis/coyote-bitstreams/loom-switch-f6m/hw/bitstreams/cyt_top.bit}
ROSE_IP=131.159.102.21; PORT=${PORT:-22500}
OUT=/home/harshanavkis/loom-experiments/jigsaw/$(date -u +%Y%m%d_%H%M%S)_bytes; mkdir -p $OUT
exec > >(tee $OUT/run.log) 2>&1
for s in $(ls -t /run/user/$(id -u)/vscode-ssh-auth-sock-* $HOME/.ssh/agent/s.* 2>/dev/null); do
    SSH_AUTH_SOCK=$s timeout 5 ssh-add -l >/dev/null 2>&1 && { export SSH_AUTH_SOCK=$s; break; }; done
on() { timeout ${T:-120} ssh -o ConnectTimeout=15 -n "$1.dos.cit.tum.de" "$2"; }
source $C/scripts/fpga/hosthog_loom.sh
hog_claim 30 amy rose || { echo "BYTES FAILED: hosthog"; exit 1; }
trap 'for h in amy rose; do on $h "sudo pkill -x loom_bytes" > /dev/null 2>&1; done; hog_release' EXIT
for h in amy rose; do
    on $h "mkdir -p $SW/coyote" && rsync -a $SW/loom_bytes $h.dos.cit.tum.de:$SW/ && rsync -a $SW/coyote/libcoyote.so $h.dos.cit.tum.de:$SW/coyote/ \
        || { echo "BYTES FAILED: rsync $h"; exit 1; }
done
md5sum $SW/loom_bytes $SW/coyote/libcoyote.so $IMG | tee $OUT/binaries.md5
(cd $C && git log -1 --format='HEAD %h %s') | tee $OUT/provenance.txt
if [ "${SETUP:-0}" = 1 ] || ! on amy "lsmod | grep -q '^loom_coyote'" || ! on rose "lsmod | grep -q '^loom_coyote'"; then
    echo "== $(date -u +%T) cards: $IMG on amy + rose"
    $C/scripts/fpga/setup_loom_hosts.sh $IMG none amy rose > $OUT/setup.log 2>&1
    grep -E '^SETUP|FAILED' $OUT/setup.log
    [ "$(grep -c '^SETUP OK' $OUT/setup.log)" = 2 ] || { echo "BYTES FAILED: setup"; exit 1; }
fi
echo "== $(date -u +%T) loom_bytes"
T=400 on rose "cd $SW && sudo timeout 300 ./loom_bytes --mem --port $PORT" > $OUT/rose.log 2>&1 & RP=$!
sleep 3
T=400 on amy "cd $SW && sudo timeout 300 ./loom_bytes --probe $ROSE_IP --port $PORT" > $OUT/amy.log 2>&1
wait $RP
echo "-- amy:"; grep -v -E '^(Queue pair|Local|Remote|Client|Server|Successfully|ERROR: Failed)' $OUT/amy.log
echo "-- rose:"; grep -v -E '^(Queue pair|Local|Remote|Client|Server|Successfully|ERROR: Failed)' $OUT/rose.log
echo "BYTES DONE ($OUT)"

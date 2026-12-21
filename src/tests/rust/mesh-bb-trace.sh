#!/usr/bin/env bash
# bash mesh-bb-trace.sh BUILD OUT
# cpp.csv contains budget, perturb flag, one-based best sweep, final relative
# residual, and all mesh-balance.sh fields for the 0,1,2 insertion order.
# history.csv contains budget, perturb flag, step, sweep, running best relative
# residual and actual impulse change (infinity norm). Record every 20- and 50-sweep
# solve and step 21 of both 300-sweep solves. The perturbation increments
# the compound middle body's 4 kg mass by one representable double.
set -euo pipefail
exec bash "$(dirname "$0")/mesh-balance.sh" "$1" "$2" --trace

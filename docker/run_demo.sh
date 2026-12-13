#!/usr/bin/env bash
# Headless demo: libpointmatcher unit tests + gravity-constrained (4-DOF) ICP demo.
set -u
SRC=/libpointmatcher
DATA=$SRC/examples/data
rc=0

echo "[demo] === 1/3 libpointmatcher unit tests (utest, incl. icp_data/force4DOFForPointToPlaneMinimizer.yaml) ==="
if $SRC/build/utest/utest --path "$DATA/" 2>&1 | tee /tmp/utest.log | grep -E "^\[  (PASSED|FAILED) |^\[==========\]|FAILED"; then :; fi
grep -q "^\[  PASSED  \]" /tmp/utest.log && ! grep -q "^\[  FAILED  \]" /tmp/utest.log || { echo "[demo] utest FAILED"; rc=1; }

echo "[demo] === 2/3 stock example: pmicp with the 4-DOF config on two real scans ==="
(cd /tmp && $SRC/build/examples/pmicp -v --config "$DATA/icp_data/force4DOFForPointToPlaneMinimizer.yaml" \
    "$DATA/cloud.00000.vtk" "$DATA/cloud.00001.vtk") > /tmp/pmicp.log 2>&1 || rc=1
grep -A5 -E "match ratio|ICP transformation" /tmp/pmicp.log

echo "[demo] === 3/3 gravity-constrained vs free ICP with known ground truth ==="
/opt/gravity_demo/build/gravity_demo "$DATA/icp_data/force4DOFForPointToPlaneMinimizer.yaml" \
    "$DATA/cloud.00000.vtk" "$DATA/cloud.00001.vtk" > /tmp/gravity.log 2>&1 || rc=1
grep -v "PointToPlaneErrorMinimizer - minimization" /tmp/gravity.log

echo
if [[ $rc -eq 0 ]]; then echo "[demo] OVERALL RESULT: PASS"; else echo "[demo] OVERALL RESULT: FAIL"; fi
exit $rc

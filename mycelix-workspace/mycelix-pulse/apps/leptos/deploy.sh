#!/usr/bin/env bash
# Mycelix Pulse — Build & Deploy
# Builds WASM release, restarts SPA service, verifies deployment.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

echo "=== Mycelix Pulse Deploy ==="

# 1. Build
echo "[1/4] Building release..."
~/.cargo/bin/trunk build --release
echo "       WASM: $(ls -lh dist/*.wasm | awk '{print $5}')"
echo "       JS:   $(ls -lh dist/*.js | awk '{print $5}')"
echo "       CSS:  $(ls -lh dist/*.css | awk '{print $5}')"

# 2. Restart SPA service
echo "[2/4] Restarting mail-spa service..."
sudo systemctl restart mail-spa 2>/dev/null || echo "       (service not yet enabled — run: sudo nixos-rebuild switch)"

# 3. Verify local
echo "[3/4] Verifying local..."
sleep 1
HTTP_CODE=$(curl -s -o /dev/null -w "%{http_code}" http://localhost:8117/ 2>/dev/null || echo "000")
if [ "$HTTP_CODE" = "200" ]; then
    echo "       localhost:8117 → HTTP $HTTP_CODE OK"
else
    echo "       localhost:8117 → HTTP $HTTP_CODE (service may need: sudo nixos-rebuild switch)"
fi

# 4. Verify public only when the owned .io route has been deployed.
# Do not probe or publish the former mail.mycelix.net hostname.
echo "[4/4] Verifying public..."
PULSE_PUBLIC_URL="${PULSE_PUBLIC_URL:-}"
if [[ "$PULSE_PUBLIC_URL" == "https://mail.luminousdynamics.io" ]]; then
    PUBLIC_CODE=$(curl -s -o /dev/null -w "%{http_code}" --max-time 5 "$PULSE_PUBLIC_URL/" 2>/dev/null || echo "000")
    if [ "$PUBLIC_CODE" = "200" ]; then
        echo "       mail.luminousdynamics.io → HTTP $PUBLIC_CODE OK"
    else
        echo "       mail.luminousdynamics.io → HTTP $PUBLIC_CODE (owned .io route not yet healthy)"
    fi
elif [ -n "$PULSE_PUBLIC_URL" ]; then
    echo "       Refusing unapproved public URL: $PULSE_PUBLIC_URL"
    exit 2
else
    echo "       Skipped: PULSE_PUBLIC_URL is unset."
    echo "       Candidate after DNS/TLS/auth verification: https://mail.luminousdynamics.io"
fi

echo ""
echo "=== Deploy complete ==="
echo "  Local:  http://localhost:8117"
echo "  Public: not configured (candidate: https://mail.luminousdynamics.io)"

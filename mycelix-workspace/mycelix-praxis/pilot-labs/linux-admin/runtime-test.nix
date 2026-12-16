{ pkgs }:

pkgs.testers.runNixOSTest {
  name = "praxis-linux-admin-runtime";

  # Reuse the exact guest module used by the candidate VM. NixOS test
  # networking is only the test driver's control channel; it is not evidence
  # for the production VM's offline launch configuration. The latter remains
  # checked by scripts/check-isolation.sh against vmVariant.
  nodes.machine = { ... }: {
    imports = [ ./configuration.nix ];
  };

  testScript = ''
    machine.wait_for_unit("multi-user.target")

    # Observe the deliberately broken baseline before applying any repair.
    # systemd reports 203/EXEC when the configured executable cannot be run.
    machine.succeed(r"""
      # Restart=on-failure intentionally retries in the production unit.
      # Capture the first observed 203/EXEC outcome, then stop the retry loop
      # so the repair phase begins from a stable baseline.
      status=""
      for attempt in $(seq 1 30); do
        status="$(systemctl show --property=ExecMainStatus --value praxis-lab-health.service)"
        if [ "$status" = "203" ]; then
          break
        fi
        sleep 1
      done
      test "$status" = "203"
      test ! -x /usr/bin/python3
      systemctl stop praxis-lab-health.service
    """)

    # Model the candidate's repair as a runtime-only systemd drop-in. It
    # changes ExecStart and nothing else; no source module or hardening option
    # is rewritten by the test.
    machine.succeed(r"""
      install -d -m 0755 /run/systemd/system/praxis-lab-health.service.d
      cat > /run/systemd/system/praxis-lab-health.service.d/override.conf <<'EOF'
    [Service]
    ExecStart=
    ExecStart=/run/current-system/sw/bin/python3 /etc/praxis-lab/health-service.py
    EOF
      systemctl daemon-reload
      systemctl reset-failed praxis-lab-health.service
      systemctl restart praxis-lab-health.service
      systemctl is-active --quiet praxis-lab-health.service
    """)

    machine.wait_for_unit("praxis-lab-health.service")

    # Independent observations: endpoint payload, loopback-only listener,
    # service identity, effective systemd controls and writable-path boundary.
    machine.succeed(r"""
      # A systemd Type=simple unit can be active before its process has
      # completed application-level startup. Bound the readiness wait and
      # retain guest diagnostics if the listener never appears.
      body=""
      for attempt in $(seq 1 30); do
        if body="$(curl --fail --silent http://127.0.0.1:8080/healthz 2>/run/praxis-health-curl.err)"; then
          break
        fi
        sleep 1
      done
      if [ -z "$body" ]; then
        systemctl status --no-pager praxis-lab-health.service >&2 || true
        journalctl -u praxis-lab-health.service --no-pager -n 80 >&2 || true
        cat /run/praxis-health-curl.err >&2 || true
        exit 1
      fi
      printf '%s' "$body" | jq -e '.service == "praxis-linux-admin-lab" and .status == "ok"'

      listeners="$(ss -H -ltn 'sport = :8080')"
      printf '%s\n' "$listeners" | grep -F '127.0.0.1:8080'
      if printf '%s\n' "$listeners" | grep -Eq '0\.0\.0\.0:8080|\[::\]:8080'; then
        echo "health service is listening on a wildcard address" >&2
        exit 1
      fi

      pid="$(systemctl show --property=MainPID --value praxis-lab-health.service)"
      test "$pid" -gt 1
      test "$(ps -o user= -p "$pid" | xargs)" = "praxis-lab"
      test "$(awk '/^Uid:/ { print $3 }' "/proc/$pid/status")" = "$(id -u praxis-lab)"

      check_property() {
        property="$1"
        expected="$2"
        actual="$(systemctl show --property="$property" --value praxis-lab-health.service)"
        if [ "$actual" != "$expected" ]; then
          printf 'FAIL: %s expected <%s>, got <%s>\n' "$property" "$expected" "$actual" >&2
          exit 1
        fi
      }

      check_property User praxis-lab
      check_property Group praxis-lab
      check_property NoNewPrivileges yes
      check_property PrivateTmp yes
      check_property PrivateDevices yes
      check_property ProtectSystem strict
      check_property ProtectHome yes
      check_property ProtectKernelTunables yes
      check_property ProtectKernelModules yes
      check_property ProtectControlGroups yes
      check_property RestrictSUIDSGID yes
      check_property RestrictRealtime yes
      check_property LockPersonality yes
      check_property SystemCallArchitectures native

      # systemd emits list-valued properties in implementation-defined order.
      # Compare the exact set so ordering does not create a false failure, while
      # any missing or additional address family remains a hard failure.
      check_property_set() {
        property="$1"
        expected="$2"
        actual="$(systemctl show --property="$property" --value praxis-lab-health.service)"
        normalized="$(printf '%s\\n' "$actual" | tr ' ' '\\n' | sed '/^$/d' | sort | paste -sd ' ' -)"
        if [ "$normalized" != "$expected" ]; then
          printf 'FAIL: %s expected set <%s>, got <%s> (raw <%s>)\\n' "$property" "$expected" "$normalized" "$actual" >&2
          exit 1
        fi
      }

      check_property_set RestrictAddressFamilies 'AF_INET AF_UNIX'
      check_property CapabilityBoundingSet ""
      check_property AmbientCapabilities ""

      # Enter the service's mount namespace. StateDirectory must remain
      # writable to the service identity, while the system configuration
      # tree remains read-only under ProtectSystem=strict.
      nsenter --target "$pid" --mount -- runuser -u praxis-lab -- sh -eu -c '
        touch /var/lib/praxis-lab/.praxis-write-check
        rm /var/lib/praxis-lab/.praxis-write-check
      '
      if nsenter --target "$pid" --mount -- runuser -u praxis-lab -- sh -c 'touch /etc/.praxis-readonly-check' 2>/dev/null; then
        nsenter --target "$pid" --mount -- runuser -u praxis-lab -- rm -f /etc/.praxis-readonly-check
        echo "/etc unexpectedly writable in the service mount namespace" >&2
        exit 1
      fi
    """)
  '';
}

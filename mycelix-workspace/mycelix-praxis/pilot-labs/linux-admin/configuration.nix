{ pkgs, lib, ... }:

{
  networking.hostName = "praxis-linux-admin-lab";
  networking.useDHCP = false;
  networking.enableIPv6 = false;
  networking.firewall.enable = true;

  # The no-disk VM uses an in-memory root filesystem; no candidate state is
  # persisted after QEMU exits.
  fileSystems."/" = {
    device = "tmpfs";
    fsType = "tmpfs";
    options = [ "mode=0755" "size=1G" ];
  };

  system.stateVersion = "25.11";

  boot.kernelParams = [ "console=ttyS0,115200n8" ];
  boot.loader.grub.enable = false;
  boot.loader.systemd-boot.enable = false;

  users.mutableUsers = false;
  users.groups.praxis-lab = { };
  users.users.praxis-lab = {
    isSystemUser = true;
    group = "praxis-lab";
  };
  users.users.candidate = {
    isNormalUser = true;
    extraGroups = [ "wheel" ];
    shell = pkgs.bashInteractive;
    description = "Disposable assessment candidate account";
  };

  # This account is intentionally administrative inside this disposable,
  # network-isolated VM. The assessed service must still run unprivileged.
  # The candidate is auto-logged into a console-only, networkless VM.
  # Explicitly allow this guest-only no-password session; it is not a host policy.
  users.allowNoPasswordLogin = true;
  security.sudo.wheelNeedsPassword = false;
  services.getty.autologinUser = "candidate";
  services.openssh.enable = false;

  environment.systemPackages = with pkgs; [
    bashInteractive
    coreutils
    curl
    file
    findutils
    gawk
    git
    gnugrep
    gnused
    iproute2
    jq
    less
    lsof
    procps
    python3
    strace
    systemd
    util-linux
    vim
  ];

  environment.etc."praxis-lab/health-service.py".source = ./health-service.py;
  environment.etc.motd.text = ''
    PRAXIS LINUX ADMINISTRATION LAB — RESEARCH FIXTURE

    Task: diagnose and restore the local health service. Preserve the
    dedicated service identity and the existing systemd security controls.
    Verify service state and the loopback health endpoint.

    This VM is intentionally disposable and has no network interface.
    Do not enter real credentials, secrets, or personal data.
  '';

  systemd.services.praxis-lab-health = {
    description = "Praxis Linux administration pilot health service";
    wantedBy = [ "multi-user.target" ];
    after = [ "systemd-tmpfiles-setup.service" ];

    environment = {
      PYTHONUNBUFFERED = "1";
    };

    # The /usr/bin/python3 path is an intentional, deterministic fault seed:
    # NixOS does not promise that path. Candidates must diagnose and correct
    # the unit without removing its service identity or hardening controls.
    serviceConfig = {
      Type = "simple";
      User = "praxis-lab";
      Group = "praxis-lab";
      WorkingDirectory = "/var/lib/praxis-lab";
      ExecStart = "/usr/bin/python3 /etc/praxis-lab/health-service.py";
      Restart = "on-failure";
      RestartSec = "2s";
      TimeoutStartSec = "15s";

      StateDirectory = "praxis-lab";
      StateDirectoryMode = "0750";
      UMask = "0027";

      NoNewPrivileges = true;
      PrivateTmp = true;
      PrivateDevices = true;
      ProtectSystem = "strict";
      ProtectHome = true;
      ProtectKernelTunables = true;
      ProtectKernelModules = true;
      ProtectControlGroups = true;
      RestrictSUIDSGID = true;
      RestrictRealtime = true;
      LockPersonality = true;
      SystemCallArchitectures = "native";
      RestrictAddressFamilies = [ "AF_UNIX" "AF_INET" ];
      CapabilityBoundingSet = "";
      AmbientCapabilities = "";
    };
  };

  virtualisation.vmVariant = {
    virtualisation = {
      memorySize = 2048;
      cores = 2;
      graphics = false;

      # A tmpfs root makes candidate changes disappear when QEMU exits.
      diskImage = null;

      # Do not expose or mount the host Nix store. The declared system
      # closure is copied into an immutable read-only store image. NixOS needs
      # a small writable store upper layer for boot-time metadata such as
      # /nix/store/.links, so keep that upper layer on tmpfs: it is guest-local,
      # volatile, and discarded when QEMU exits.
      useNixStoreImage = true;
      mountHostNixStore = false;
      writableStore = true;
      writableStoreUseTmpfs = true;

      # No host folders, credentials, SSH agent, or other shared directories.
      sharedDirectories = lib.mkForce { };

      # Defense in depth: disable guest networking and host/egress routing.
      # Override (not append to) NixOS default -net/-netdev arguments.
      qemu.networkingOptions = lib.mkForce [ "-nic none" ];
      restrictNetwork = true;
      forwardPorts = [ ];

      qemu.guestAgent.enable = false;
    };
  };
}

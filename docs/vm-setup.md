# VM setup: Quartus II 11.0 in the Win10 VM

Quartus runs in the Windows 10 KVM guest and reads project files over virtiofs. This repo gets its own
share, next to the existing `~/win10` one.

## 1. Second virtiofs share (host side)

Shut the VM off first.

**In virt-manager:** Add Hardware → Filesystem.
- Driver: virtiofs
- Source path: `/home/samwarr/onechip8088`
- Target path: `onechip8088`

**Or with virsh:** run `virsh edit <vm>` and add this next to the existing `<filesystem>` element:

```xml
<filesystem type="mount" accessmode="passthrough">
  <driver type="virtiofs"/>
  <source dir="/home/samwarr/onechip8088"/>
  <target dir="onechip8088"/>
</filesystem>
```

The shared-memory backing virtiofs needs is already configured, because the first share needs it too.
To find the existing share's tag, run `virsh dumpxml <vm> | grep -A4 '<filesystem'`.

## 2. Second share (Windows side)

The stock **VirtIO-FS Service** (`VirtioFsSvc`) mounts only one share. For two, use WinFsp's launcher,
as the virtio-win and Red Hat docs describe. In an admin PowerShell:

```powershell
Stop-Service VirtioFsSvc
Set-Service VirtioFsSvc -StartupType Manual

& "C:\Program Files (x86)\WinFsp\bin\fsreg.bat" virtiofs "C:\Program Files\Virtio-Win\VioFS\virtiofs.exe" "-t %1 -m %2"

# One instance per share: instance name, tag (case-sensitive), drive letter
& "C:\Program Files (x86)\WinFsp\bin\launchctl-x64.exe" start virtiofs viofsZ <existing-tag> Z:
& "C:\Program Files (x86)\WinFsp\bin\launchctl-x64.exe" start virtiofs viofsY onechip8088 Y:
```

To make the mounts survive reboots, put the two `launchctl-x64.exe start` lines in a scheduled task
that runs at startup with highest privileges. The paths can differ between virtio-win and WinFsp
versions.

**Fallback (no second share):** bind-mount this repo into the existing share, then restart the VM.
`virtiofsd` may not see mounts created after it started.

```sh
mkdir -p ~/win10/onechip8088
sudo mount --bind ~/onechip8088 ~/win10/onechip8088
# to make it permanent, add to /etc/fstab:
# /home/samwarr/onechip8088  /home/samwarr/win10/onechip8088  none  bind  0  0
```

## 3. Remote builds (option A in PLAN.md, once the VM is healthy)

1. Settings → System → Optional features → add **OpenSSH Server**. Then, in an admin PowerShell:
   `Start-Service sshd; Set-Service sshd -StartupType Automatic`
2. Add the host's public key to `C:\Users\<you>\.ssh\authorized_keys`. For an account in the
   Administrators group, Windows reads `C:\ProgramData\ssh\administrators_authorized_keys` instead.
3. Put Quartus's `bin` directory on the system PATH (for example `C:\altera\11.0\quartus\bin`).
4. Keep the USB-Blaster permanently redirected to the VM (virt-manager USB redirection).

Claude can then drive it from Linux. The default OpenSSH shell is cmd.exe:

```sh
ssh win10 "cd /d Y:\<project dir> && quartus_sh --flow compile <project>"
ssh win10 "cd /d Y:\<project dir> && quartus_pgm -c USB-Blaster -m AS -o p;<project>.pof"
```

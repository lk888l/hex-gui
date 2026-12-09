//! Linux system-level privilege elevation (Polkit / `pkexec`) for HPM USB DFU
//! (`34b7:beef`).
//!
//! Instead of running the entire WebKitGTK / Tauri GUI as `root`, we check
//! whether the current user already has read/write access to the HPM USB
//! Bootloader (`34b7:beef`) and, when needed, invoke `pkexec` to display the
//! native desktop administrator password dialog, install the narrow `34b7:beef`
//! udev rule, reload/trigger udev, and update any currently attached device
//! node permissions.

use serde::Serialize;

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct UsbPermissionStatusDto {
    pub platform_requires_check: bool,
    pub authorized: bool,
    /// `"not_applicable"` | `"root"` | `"udev_rule"` | `"missing_permission"`
    pub status: &'static str,
    pub pkexec_available: bool,
    pub rule_path: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct UsbAuthorizationResultDto {
    /// `"already_authorized"` | `"authorized"` | `"cancelled"`
    pub outcome: &'static str,
    pub status: UsbPermissionStatusDto,
}

#[cfg(not(target_os = "linux"))]
pub fn check_usb_permission() -> UsbPermissionStatusDto {
    UsbPermissionStatusDto {
        platform_requires_check: false,
        authorized: true,
        status: "not_applicable",
        pkexec_available: false,
        rule_path: None,
    }
}

#[cfg(not(target_os = "linux"))]
pub fn authorize_usb_with_pkexec() -> Result<UsbAuthorizationResultDto, String> {
    Ok(UsbAuthorizationResultDto {
        outcome: "already_authorized",
        status: check_usb_permission(),
    })
}

#[cfg(target_os = "linux")]
mod imp {
    use super::{UsbAuthorizationResultDto, UsbPermissionStatusDto};
    use std::fs::{self, OpenOptions};
    use std::io::Write;
    use std::os::unix::fs::PermissionsExt;
    use std::path::{Path, PathBuf};
    use std::process::{Command, Output, Stdio};

    const HPM_USB_VID_HEX: &str = "34b7";
    const HPM_USB_PID_HEX: &str = "beef";
    const UDEV_RULE_FILENAME: &str = "99-hexmeow-hpm-dfu.rules";
    const SYSTEM_UDEV_DIRS: &[&str] = &[
        "/etc/udev/rules.d",
        "/run/udev/rules.d",
        "/lib/udev/rules.d",
        "/usr/lib/udev/rules.d",
    ];
    pub(super) const INSTALLED_HELPER_PATH: &str = "/usr/lib/hexmeow-gui/hpm-usb-dfu-auth";
    pub(super) const INSTALLED_POLICY_PATH: &str =
        "/usr/share/polkit-1/actions/com.hexmecha.hex-motor-gui.policy";

    /// Single source of truth for the hardcoded, injection-free POSIX shell
    /// script executed via `pkexec`.
    pub(super) const PKEXEC_INSTALL_UDEV_SCRIPT: &str =
        include_str!("../linux/hpm-usb-dfu-auth.sh");

    #[derive(Debug, PartialEq, Eq)]
    pub(super) enum PkexecMode {
        /// Installed `.deb`/`.rpm` helper backed by a Polkit `.policy` file so
        /// the desktop prompt displays a clean localized message ("需要身份认证").
        InstalledHelper(PathBuf),
        /// Fallback for dev / AppImage runs: invoke `/bin/sh` with no `-c`
        /// arguments and feed the script over `stdin` so the Polkit prompt
        /// never prints the multi-line shell script.
        StdinShell,
    }

    #[derive(Debug, PartialEq, Eq)]
    pub(super) enum PkexecOutcome {
        Succeeded,
        Cancelled,
        Failed(String),
    }

    pub(super) fn select_pkexec_mode(helper: &Path, policy: &Path) -> PkexecMode {
        let helper_executable = fs::metadata(helper)
            .map(|m| m.is_file() && (m.permissions().mode() & 0o111 != 0))
            .unwrap_or(false);
        if helper_executable && policy.is_file() {
            PkexecMode::InstalledHelper(helper.to_path_buf())
        } else {
            PkexecMode::StdinShell
        }
    }

    fn run_pkexec(pkexec: &Path, mode: PkexecMode) -> Result<Output, String> {
        match mode {
            PkexecMode::InstalledHelper(helper) => Command::new(pkexec)
                .arg("--disable-internal-agent")
                .arg(helper)
                .stdin(Stdio::null())
                .output()
                .map_err(|error| format!("failed to launch pkexec: {error}")),
            PkexecMode::StdinShell => {
                let mut child = Command::new(pkexec)
                    .args(["--disable-internal-agent", "/bin/sh"])
                    .stdin(Stdio::piped())
                    .stdout(Stdio::piped())
                    .stderr(Stdio::piped())
                    .spawn()
                    .map_err(|error| format!("failed to launch pkexec: {error}"))?;
                if let Some(mut stdin) = child.stdin.take() {
                    if let Err(error) = stdin.write_all(PKEXEC_INSTALL_UDEV_SCRIPT.as_bytes()) {
                        if error.kind() != std::io::ErrorKind::BrokenPipe {
                            log::warn!(
                                "failed to write USB udev setup script to pkexec stdin: {error}"
                            );
                        }
                    }
                }
                child
                    .wait_with_output()
                    .map_err(|error| format!("failed waiting for pkexec: {error}"))
            }
        }
    }

    pub(super) fn parse_euid_from_proc_status(status: &str) -> Option<u32> {
        for line in status.lines() {
            if let Some(rest) = line.strip_prefix("Uid:") {
                let mut fields = rest.split_whitespace();
                let _real = fields.next()?;
                let effective = fields.next()?;
                return effective.parse::<u32>().ok();
            }
        }
        None
    }

    fn is_effective_root() -> bool {
        fs::read_to_string("/proc/self/status")
            .ok()
            .and_then(|s| parse_euid_from_proc_status(&s))
            == Some(0)
    }

    pub(super) fn rule_line_grants_hpm_usb(line: &str) -> bool {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            return false;
        }
        let lower = trimmed.to_ascii_lowercase();
        let has_vid = lower.contains("idvendor") && lower.contains(HPM_USB_VID_HEX);
        let has_pid = lower.contains("idproduct") && lower.contains(HPM_USB_PID_HEX);
        let grants_access = lower.contains("tag+=\"uaccess\"")
            || lower.contains("mode=\"0666\"")
            || lower.contains("mode=\"0660\"");
        has_vid && has_pid && grants_access
    }

    pub(super) fn udev_rule_grants_hpm_usb(contents: &str) -> bool {
        contents.lines().any(rule_line_grants_hpm_usb)
    }

    pub(super) fn find_installed_hpm_udev_rule(dirs: &[&Path]) -> Option<PathBuf> {
        for dir in dirs {
            let managed = dir.join(UDEV_RULE_FILENAME);
            if let Ok(content) = fs::read_to_string(&managed) {
                if udev_rule_grants_hpm_usb(&content) {
                    return Some(managed);
                }
            }
        }
        for dir in dirs {
            let Ok(entries) = fs::read_dir(dir) else {
                continue;
            };
            let mut paths: Vec<PathBuf> = entries
                .flatten()
                .map(|entry| entry.path())
                .filter(|path| path.extension().and_then(|e| e.to_str()) == Some("rules"))
                .collect();
            paths.sort();
            for path in paths {
                if let Ok(content) = fs::read_to_string(&path) {
                    if udev_rule_grants_hpm_usb(&content) {
                        return Some(path);
                    }
                }
            }
        }
        None
    }

    pub(super) fn find_connected_hpm_usb_nodes(
        sysfs_usb_devices: &Path,
        dev_bus_usb: &Path,
    ) -> Vec<PathBuf> {
        let Ok(entries) = fs::read_dir(sysfs_usb_devices) else {
            return Vec::new();
        };
        let mut nodes = Vec::new();
        for entry in entries.flatten() {
            let dev_dir = entry.path();
            let Ok(vid) = fs::read_to_string(dev_dir.join("idVendor")) else {
                continue;
            };
            let Ok(pid) = fs::read_to_string(dev_dir.join("idProduct")) else {
                continue;
            };
            if !vid.trim().eq_ignore_ascii_case(HPM_USB_VID_HEX)
                || !pid.trim().eq_ignore_ascii_case(HPM_USB_PID_HEX)
            {
                continue;
            }
            let Ok(bus_str) = fs::read_to_string(dev_dir.join("busnum")) else {
                continue;
            };
            let Ok(dev_str) = fs::read_to_string(dev_dir.join("devnum")) else {
                continue;
            };
            let (Ok(bus), Ok(dev)) = (bus_str.trim().parse::<u32>(), dev_str.trim().parse::<u32>())
            else {
                continue;
            };
            nodes.push(dev_bus_usb.join(format!("{bus:03}/{dev:03}")));
        }
        nodes.sort();
        nodes
    }

    fn is_node_read_write(path: &Path) -> bool {
        OpenOptions::new().read(true).write(true).open(path).is_ok()
    }

    fn find_pkexec() -> Option<PathBuf> {
        for candidate in ["/usr/bin/pkexec", "/bin/pkexec"] {
            let path = Path::new(candidate);
            if path.is_file() {
                return Some(path.to_path_buf());
            }
        }
        let path_var = std::env::var_os("PATH")?;
        for dir in std::env::split_paths(&path_var) {
            let candidate = dir.join("pkexec");
            if candidate.is_file() {
                return Some(candidate);
            }
        }
        None
    }

    pub(super) fn classify_pkexec_output(code: Option<i32>, stderr: &str) -> PkexecOutcome {
        if code == Some(0) {
            return PkexecOutcome::Succeeded;
        }
        let trimmed = stderr.trim();
        let lower = trimmed.to_ascii_lowercase();
        if code == Some(126) || lower.contains("dismissed") || lower.contains("request dismissed") {
            return PkexecOutcome::Cancelled;
        }
        if code == Some(127) {
            if lower.contains("no authentication agent") {
                return PkexecOutcome::Failed(
                    "No desktop Polkit authentication agent is running; start a Polkit agent or install the 34b7:beef udev rule with sudo.".into(),
                );
            }
            if !trimmed.is_empty() {
                return PkexecOutcome::Failed(format!("System authorization failed: {trimmed}"));
            }
            return PkexecOutcome::Failed(
                "System authorization was denied or no desktop authentication agent was available."
                    .into(),
            );
        }
        if !trimmed.is_empty() {
            PkexecOutcome::Failed(format!(
                "Failed to configure USB DFU permissions: {trimmed}"
            ))
        } else {
            PkexecOutcome::Failed(format!(
                "Failed to configure USB DFU permissions (pkexec exited with {:?}).",
                code
            ))
        }
    }

    pub fn check_usb_permission() -> UsbPermissionStatusDto {
        let pkexec_available = find_pkexec().is_some();
        let dirs: Vec<&Path> = SYSTEM_UDEV_DIRS.iter().map(Path::new).collect();
        let rule_path = find_installed_hpm_udev_rule(&dirs);
        if is_effective_root() {
            return UsbPermissionStatusDto {
                platform_requires_check: true,
                authorized: true,
                status: "root",
                pkexec_available,
                rule_path: rule_path.map(|p| p.display().to_string()),
            };
        }

        let connected = find_connected_hpm_usb_nodes(
            Path::new("/sys/bus/usb/devices"),
            Path::new("/dev/bus/usb"),
        );
        let all_connected_writable = connected.iter().all(|node| is_node_read_write(node));
        let authorized = rule_path.is_some() && all_connected_writable;
        UsbPermissionStatusDto {
            platform_requires_check: true,
            authorized,
            status: if authorized {
                "udev_rule"
            } else {
                "missing_permission"
            },
            pkexec_available,
            rule_path: rule_path.map(|p| p.display().to_string()),
        }
    }

    pub fn authorize_usb_with_pkexec() -> Result<UsbAuthorizationResultDto, String> {
        let current = check_usb_permission();
        if current.authorized {
            return Ok(UsbAuthorizationResultDto {
                outcome: "already_authorized",
                status: current,
            });
        }

        let pkexec = find_pkexec().ok_or_else(|| {
            "pkexec was not found on this system. Install polkit/pkexec or add the 34b7:beef udev rule with sudo.".to_string()
        })?;

        let mode = select_pkexec_mode(
            Path::new(INSTALLED_HELPER_PATH),
            Path::new(INSTALLED_POLICY_PATH),
        );
        log::info!(
            "requesting Linux system authorization via {} ({mode:?}) for HPM USB DFU (34b7:beef)",
            pkexec.display()
        );
        let output = run_pkexec(&pkexec, mode)?;

        let stderr = String::from_utf8_lossy(&output.stderr);
        match classify_pkexec_output(output.status.code(), &stderr) {
            PkexecOutcome::Cancelled => {
                log::info!("user dismissed Linux system authorization dialog for USB DFU");
                Ok(UsbAuthorizationResultDto {
                    outcome: "cancelled",
                    status: check_usb_permission(),
                })
            }
            PkexecOutcome::Failed(message) => {
                log::warn!("Linux USB DFU authorization failed: {message}");
                Err(message)
            }
            PkexecOutcome::Succeeded => {
                let after = check_usb_permission();
                if after.authorized {
                    log::info!(
                        "Linux USB DFU permissions configured (rule={:?})",
                        after.rule_path
                    );
                    Ok(UsbAuthorizationResultDto {
                        outcome: "authorized",
                        status: after,
                    })
                } else {
                    Err(
                        "System authorization succeeded, but HPM USB Bootloader (34b7:beef) access could not be verified. Reconnect the USB device or check udev rules."
                            .into(),
                    )
                }
            }
        }
    }
}

#[cfg(target_os = "linux")]
pub use imp::{authorize_usb_with_pkexec, check_usb_permission};

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::imp::*;
    use std::fs;
    use std::io::Write;
    use std::os::unix::fs::PermissionsExt;
    use std::path::Path;
    use std::process::{Command, Stdio};

    #[test]
    fn parses_effective_uid_from_proc_status() {
        let root_status =
            "Name:\thex-motor-gui\nUid:\t1000\t0\t0\t0\nGid:\t1000\t1000\t1000\t1000\n";
        assert_eq!(parse_euid_from_proc_status(root_status), Some(0));

        let user_status = "Name:\thex-motor-gui\nUid:\t1000\t1000\t1000\t1000\n";
        assert_eq!(parse_euid_from_proc_status(user_status), Some(1000));
        assert_eq!(parse_euid_from_proc_status("Name:\tfoo\n"), None);
    }

    #[test]
    fn matches_only_active_hpm_usb_udev_rules() {
        assert!(udev_rule_grants_hpm_usb(
            "# comment\nSUBSYSTEM==\"usb\", ATTR{idVendor}==\"34b7\", ATTR{idProduct}==\"beef\", MODE=\"0666\", TAG+=\"uaccess\"\n"
        ));
        assert!(udev_rule_grants_hpm_usb(
            "SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"34B7\", ATTRS{idProduct}==\"BEEF\", TAG+=\"uaccess\"\n"
        ));
        // Commented-out rule must not count.
        assert!(!udev_rule_grants_hpm_usb(
            "# SUBSYSTEM==\"usb\", ATTR{idVendor}==\"34b7\", ATTR{idProduct}==\"beef\", MODE=\"0666\"\n"
        ));
        // Unrelated USB VID/PID must not count.
        assert!(!udev_rule_grants_hpm_usb(
            "SUBSYSTEM==\"usb\", ATTR{idVendor}==\"1209\", ATTR{idProduct}==\"2323\", MODE=\"0660\", GROUP=\"plugdev\"\n"
        ));
        // Matching VID/PID without any permission grant must not count.
        assert!(!udev_rule_grants_hpm_usb(
            "SUBSYSTEM==\"usb\", ATTR{idVendor}==\"34b7\", ATTR{idProduct}==\"beef\", SYMLINK+=\"hpm\"\n"
        ));
    }

    #[test]
    fn classifies_pkexec_outcomes() {
        assert_eq!(
            classify_pkexec_output(Some(0), ""),
            PkexecOutcome::Succeeded
        );
        assert_eq!(
            classify_pkexec_output(
                Some(126),
                "Error executing command as another user: Request dismissed"
            ),
            PkexecOutcome::Cancelled
        );
        assert_eq!(
            classify_pkexec_output(Some(127), "Request dismissed by user"),
            PkexecOutcome::Cancelled
        );
        match classify_pkexec_output(
            Some(127),
            "Error executing command as another user: No authentication agent found.",
        ) {
            PkexecOutcome::Failed(msg) => assert!(msg.contains("Polkit authentication agent")),
            other => panic!("unexpected outcome: {other:?}"),
        }
    }

    #[test]
    fn pkexec_shell_script_has_valid_posix_syntax_over_stdin() {
        let mut child = Command::new("/bin/sh")
            .arg("-n")
            .stdin(Stdio::piped())
            .spawn()
            .expect("invoke /bin/sh -n");
        child
            .stdin
            .take()
            .unwrap()
            .write_all(PKEXEC_INSTALL_UDEV_SCRIPT.as_bytes())
            .expect("pipe script into /bin/sh -n");
        let status = child.wait().expect("wait for /bin/sh -n");
        assert!(status.success(), "POSIX shell syntax check failed");
        assert!(
            PKEXEC_INSTALL_UDEV_SCRIPT.len() < 4096,
            "script must stay well below POSIX PIPE_BUF so non-blocking stdin writes never deadlock"
        );
    }

    #[test]
    fn selects_polkit_helper_only_when_policy_and_executable_helper_exist() {
        let base =
            std::env::temp_dir().join(format!("hex-gui-polkit-mode-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        fs::create_dir_all(&base).unwrap();
        let helper = base.join("hpm-usb-dfu-auth");
        let policy = base.join("com.hexmecha.hex-motor-gui.policy");

        assert_eq!(select_pkexec_mode(&helper, &policy), PkexecMode::StdinShell);

        fs::write(&helper, "#!/bin/sh\n").unwrap();
        fs::set_permissions(&helper, fs::Permissions::from_mode(0o644)).unwrap();
        fs::write(&policy, "<policyconfig/>").unwrap();
        // Non-executable helper must fall back to StdinShell.
        assert_eq!(select_pkexec_mode(&helper, &policy), PkexecMode::StdinShell);

        fs::set_permissions(&helper, fs::Permissions::from_mode(0o755)).unwrap();
        assert_eq!(
            select_pkexec_mode(&helper, &policy),
            PkexecMode::InstalledHelper(helper.clone())
        );

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn bundled_polkit_policy_matches_installed_helper_and_clean_prompt() {
        let policy = include_str!("../linux/com.hexmecha.hex-motor-gui.policy");
        assert!(policy.contains(INSTALLED_HELPER_PATH));
        assert!(policy.contains("<message xml:lang=\"zh_CN\">需要身份认证</message>"));
        assert!(policy.contains("<message>Authentication is required</message>"));
    }

    #[test]
    fn finds_connected_hpm_usb_nodes_in_mock_sysfs() {
        let base =
            std::env::temp_dir().join(format!("hex-gui-usb-auth-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let sysfs = base.join("sysfs");
        let matching = sysfs.join("3-1");
        let other = sysfs.join("3-2");
        fs::create_dir_all(&matching).unwrap();
        fs::create_dir_all(&other).unwrap();

        fs::write(matching.join("idVendor"), "34b7\n").unwrap();
        fs::write(matching.join("idProduct"), "beef\n").unwrap();
        fs::write(matching.join("busnum"), "3\n").unwrap();
        fs::write(matching.join("devnum"), "10\n").unwrap();

        fs::write(other.join("idVendor"), "1209\n").unwrap();
        fs::write(other.join("idProduct"), "2323\n").unwrap();
        fs::write(other.join("busnum"), "3\n").unwrap();
        fs::write(other.join("devnum"), "11\n").unwrap();

        let nodes = find_connected_hpm_usb_nodes(&sysfs, Path::new("/dev/bus/usb"));
        assert_eq!(nodes, vec![Path::new("/dev/bus/usb/003/010").to_path_buf()]);

        let rules_dir = base.join("rules.d");
        fs::create_dir_all(&rules_dir).unwrap();
        assert!(find_installed_hpm_udev_rule(&[rules_dir.as_path()]).is_none());

        let rule_file = rules_dir.join("99-hexmeow-hpm-dfu.rules");
        fs::write(
            &rule_file,
            "SUBSYSTEM==\"usb\", ATTR{idVendor}==\"34b7\", ATTR{idProduct}==\"beef\", MODE=\"0666\", TAG+=\"uaccess\"\n",
        )
        .unwrap();
        assert_eq!(
            find_installed_hpm_udev_rule(&[rules_dir.as_path()]),
            Some(rule_file)
        );

        let _ = fs::remove_dir_all(&base);
    }
}

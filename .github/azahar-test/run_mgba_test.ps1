# mGBA 3DS dynarec - speed and picture test in mGBA's own test Azahar copy.
# Runs Metroid Fusion (no input: the opening intro cutscene plays, not gameplay) for 2400 GBA frames in each test
# build, records 3DS CPU work per frame as Azahar counts it, and checks the saved
# frames against the interpreter / stock builds. Writes results.txt here.
# Never touches the main Azahar (Documents\3DS\Azahar): it only starts and stops
# the test Azahar process it launched itself.
param([string[]]$Only = @())
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
# mGBA's own portable Azahar copy, next to the "Azahar test" folder: other
# cores' tests use their own copies, so runs never interfere.
$testaz = Join-Path (Split-Path -Parent $here) 'Azahar-mGBA-Test'
$az = Join-Path $testaz 'azahar.exe'
$sd = Join-Path $testaz 'AppData\sdmc'
$rom = Join-Path $sd 'roms\gba\Metroid Fusion.gba'
$keep = Join-Path $here 'test output'
$bin = Join-Path $here 'builds'

# Azahar runs on its own hidden Windows desktop: nothing appears on screen,
# in the taskbar or takes focus. The desktop is closed after each run.
Add-Type @'
using System; using System.Runtime.InteropServices;
public static class AzWin {
  public delegate bool EnumProc(IntPtr h, IntPtr l);
  [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
  public struct STARTUPINFO { public int cb; public string lpReserved; public string lpDesktop; public string lpTitle;
    public int dwX, dwY, dwXSize, dwYSize, dwXCountChars, dwYCountChars, dwFillAttribute, dwFlags; public short wShowWindow, cbReserved2;
    public IntPtr lpReserved2, hStdInput, hStdOutput, hStdError; }
  [StructLayout(LayoutKind.Sequential)]
  public struct PROCESS_INFORMATION { public IntPtr hProcess, hThread; public int dwProcessId, dwThreadId; }
  [DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)] public static extern IntPtr CreateDesktop(string name, IntPtr dev, IntPtr mode, uint flags, uint access, IntPtr sa);
  [DllImport("user32.dll")] public static extern bool CloseDesktop(IntPtr h);
  [DllImport("user32.dll")] public static extern bool EnumDesktopWindows(IntPtr d, EnumProc f, IntPtr l);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc f, IntPtr l);
  [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
  [DllImport("user32.dll")] public static extern bool PostMessage(IntPtr h, uint m, IntPtr w, IntPtr l);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)] public static extern bool CreateProcess(string app, string cmd, IntPtr pa, IntPtr ta, bool inherit, uint flags, IntPtr env, string dir, ref STARTUPINFO si, out PROCESS_INFORMATION pi);
  [DllImport("kernel32.dll")] public static extern bool CloseHandle(IntPtr h);
  public static IntPtr Desk = IntPtr.Zero; public static string DeskName;
  public static int Start(string exe, string args, string dir) {
    DeskName = "mgbatest_" + System.Diagnostics.Process.GetCurrentProcess().Id;
    Desk = CreateDesktop(DeskName, IntPtr.Zero, IntPtr.Zero, 0, 0x10000000, IntPtr.Zero);
    if (Desk == IntPtr.Zero) throw new Exception("CreateDesktop failed " + Marshal.GetLastWin32Error());
    STARTUPINFO si = new STARTUPINFO(); si.cb = Marshal.SizeOf(si); si.lpDesktop = "winsta0\\" + DeskName;
    PROCESS_INFORMATION pi;
    if (!CreateProcess(exe, "\"" + exe + "\" " + args, IntPtr.Zero, IntPtr.Zero, false, 0x08000000, IntPtr.Zero, dir, ref si, out pi))
      throw new Exception("CreateProcess failed " + Marshal.GetLastWin32Error());
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess); return pi.dwProcessId;
  }
  // Ask the app's windows on the hidden desktop to close (flushes Azahar cleanly).
  public static int Close(uint pid) { int n = 0; if (Desk == IntPtr.Zero) return 0;
    EnumDesktopWindows(Desk, (h, l) => { uint p; GetWindowThreadProcessId(h, out p); if (p == pid) { PostMessage(h, 0x10, IntPtr.Zero, IntPtr.Zero); n++; } return true; }, IntPtr.Zero); return n; }
  // Count visible windows of pid on the user's (default) desktop: must stay 0.
  public static int VisibleOnDefault(uint pid) { int n = 0; EnumWindows((h, l) => { uint p; GetWindowThreadProcessId(h, out p); if (p == pid && IsWindowVisible(h)) n++; return true; }, IntPtr.Zero); return n; }
  public static void EndDesk() { if (Desk != IntPtr.Zero) { CloseDesktop(Desk); Desk = IntPtr.Zero; } }
}
'@

# Id, label, app, kind (s = standalone, r = RetroArch), dynarec setting, out dir name
$variants = @(
  @{ Id = 's_stock';  Label = 'Standalone stock (master 190a68d)';     App = 'mgba_test_stock.3dsx'; Kind = 's'; Dyn = 1 },
  @{ Id = 's_v0105';  Label = 'Standalone official 0.10.5';           App = 'mgba_test_v0105.3dsx'; Kind = 's'; Dyn = 1 },
  @{ Id = 's_interp'; Label = 'Standalone dynarec build, dynarec OFF'; App = 'mgba_test_dyn.3dsx';   Kind = 's'; Dyn = 0 },
  @{ Id = 's_dyn';    Label = 'Standalone dynarec build, dynarec ON';  App = 'mgba_test_dyn.3dsx';   Kind = 's'; Dyn = 1 },
  @{ Id = 's_opt3';   Label = 'Standalone opt3, dynarec ON';           App = 'mgba_test_opt3.3dsx';  Kind = 's'; Dyn = 1 },
  @{ Id = 's_opt3d';  Label = 'Standalone opt3, dynarec ON, deferred video'; App = 'mgba_test_opt3.3dsx'; Kind = 's'; Dyn = 1; Video = 2 },
  @{ Id = 'r_stock';  Label = 'RetroArch stock mGBA core (7a12d6d)';   App = 'ra_test_stock.3dsx';   Kind = 'r'; Dyn = 1; Out = 'test_stock' },
  @{ Id = 'r_interp'; Label = 'RetroArch dynarec core, dynarec OFF';   App = 'ra_test_dyn.3dsx';     Kind = 'r'; Dyn = 0; Out = 'test_dyn' },
  @{ Id = 'r_dyn';    Label = 'RetroArch dynarec core, dynarec ON';    App = 'ra_test_dyn.3dsx';     Kind = 'r'; Dyn = 1; Out = 'test_dyn' },
  @{ Id = 'r_opt3';   Label = 'RetroArch opt3 core, dynarec ON (deferred video)'; App = 'ra_test_opt3.3dsx'; Kind = 'r'; Dyn = 1; Out = 'test_opt3' }
)
$all = $variants
$run = if ($Only.Count) { @($variants | Where-Object { $Only -contains $_.Id }) } else { $variants }

New-Item -ItemType Directory -Force -Path $keep | Out-Null
$raCfg = Join-Path $sd 'retroarch\retroarch.cfg'
$raCfgBak = "$raCfg.before-mgba-test"
if ((Test-Path $raCfg) -and -not (Test-Path $raCfgBak)) { Copy-Item $raCfg $raCfgBak }

function Prepare($v) {
  if ($v.Kind -eq 's') {
    $t = Join-Path $sd 'mgba-test'
    if (Test-Path $t) { Remove-Item -Recurse -Force $t }
    New-Item -ItemType Directory -Force -Path $t | Out-Null
    Copy-Item $rom (Join-Path $t 'rom.gba')
    [IO.File]::WriteAllText((Join-Path $t 'variant.txt'), $v.Id)
    $cfgDir = Join-Path $sd 'mGBA'
    New-Item -ItemType Directory -Force -Path $cfgDir | Out-Null
    $c = "[ports.3ds]`nautoload=0`nautosave=0`nthreadedVideo=$([int]$v.Video)`nidleOptimization=remove`nframeskip=0`nmute=0`ndynarec=$($v.Dyn)`n"
    [IO.File]::WriteAllText((Join-Path $cfgDir 'config.ini'), $c)
    return (Join-Path $t ('out_' + $v.Id))
  }
  $e2e = Join-Path $sd 'retroarch\e2e'
  foreach ($d in @('saves', 'states', ('out_' + $v.Out))) { $p = Join-Path $e2e $d; if (Test-Path $p) { Remove-Item -Recurse -Force $p } }
  Remove-Item -Force (Join-Path $e2e 'dynarec.txt') -ErrorAction SilentlyContinue
  [IO.File]::WriteAllText((Join-Path $e2e 'autoload.txt'), 'sdmc:/retroarch/e2e/Metroid Fusion.gba')
  $cfg = "config_save_on_exit = `"false`"`nmenu_driver = `"rgui`"`nvideo_font_enable = `"false`"`nmenu_show_load_content_animation = `"false`"`n" +
         "log_verbosity = `"true`"`nlog_to_file = `"true`"`nlog_to_file_timestamp = `"false`"`nfrontend_log_level = `"0`"`nlibretro_log_level = `"0`"`n" +
         "savefile_directory = `"sdmc:/retroarch/e2e/saves`"`nsavestate_directory = `"sdmc:/retroarch/e2e/states`"`nsavestate_auto_load = `"false`"`n"
  [IO.File]::WriteAllText($raCfg, $cfg)
  $state = if ($v.Dyn) { 'enabled' } else { 'disabled' }
  $opts = "mgba_dynarec = `"$state`"`nmgba_idle_optimization = `"Remove Known`"`nmgba_frameskip = `"disabled`"`n"
  foreach ($n in @('mGBA', 'mGBA Dynarec')) {
    $d = Join-Path $sd "retroarch\config\$n"
    New-Item -ItemType Directory -Force -Path $d | Out-Null
    [IO.File]::WriteAllText((Join-Path $d "$n.opt"), $opts)
  }
  [IO.File]::WriteAllText((Join-Path $sd 'retroarch\retroarch-core-options.cfg'), $opts)
  return (Join-Path $e2e ('out_' + $v.Out))
}

function Run-One($v) {
  $out = Prepare $v
  $log = Join-Path $out 'log.txt'
  Write-Host ("  {0} ..." -f $v.Label)
  $app = Join-Path $bin $v.App
  $azPid = [AzWin]::Start($az, ('"' + $app + '"'), $testaz)
  $p = Get-Process -Id $azPid
  $script:started += $azPid
  $deadline = (Get-Date).AddSeconds(900)
  $line = $null
  try {
    while ((Get-Date) -lt $deadline) {
      Start-Sleep -Seconds 2
      $vis = [AzWin]::VisibleOnDefault([uint32]$azPid)
      if ($vis) { $script:visible += $vis; Write-Host "  WARNING: $vis Azahar window(s) visible on the user's desktop" }
      if (Test-Path $log) { $line = Select-String -Path $log -Pattern '^DONE' | Select-Object -First 1 }
      if ($line -or $p.HasExited) { break }
    }
  } finally {
    if (-not $p.HasExited) { $null = [AzWin]::Close([uint32]$azPid); if (-not $p.WaitForExit(15000)) { Stop-Process -Id $azPid -Force } }
    [AzWin]::EndDesk()
  }
  Start-Sleep -Seconds 2
  $dest = Join-Path $keep $v.Id
  if (Test-Path $dest) { Remove-Item -Recurse -Force $dest }
  New-Item -ItemType Directory -Force -Path $dest | Out-Null
  if (Test-Path $out) { Copy-Item (Join-Path $out '*') $dest -Force }
  if ($v.Kind -eq 'r') {
    $dt = Join-Path $sd 'retroarch\e2e\dynarec.txt'; if (Test-Path $dt) { Copy-Item $dt $dest }
    $rl = Join-Path $sd 'retroarch\retroarch.log'; if (Test-Path $rl) { Copy-Item $rl $dest }
  }
  return $line
}

function Frames($dir) {
  $h = @{}
  foreach ($f in Get-ChildItem $dir -Filter *.raw -ErrorAction SilentlyContinue) { $h[$f.Name] = (Get-FileHash $f.FullName -Algorithm SHA256).Hash }
  return $h
}

if (Get-Process -Name azahar -ErrorAction SilentlyContinue | Where-Object { $_.Path -eq $az }) {
  Write-Host 'The test Azahar is running. Close it and run this again.'; exit 1
}
$script:started = @(); $script:visible = 0
foreach ($v in $run) {
  try { $null = Run-One $v } catch { Write-Host "  ERROR in $($v.Id): $_ at line $($_.InvocationInfo.ScriptLineNumber)" }
}
# Nothing may linger: every Azahar this script started must be gone.
$left = @($script:started | ForEach-Object { Get-Process -Id $_ -ErrorAction SilentlyContinue })
if ($left.Count) { $left | Stop-Process -Force; Write-Host "  closed $($left.Count) leftover Azahar process(es)" }
$cleanup = "cleanup: $($script:started.Count) Azahar runs on a hidden desktop, windows seen on user's desktop: $($script:visible), left running after: $($left.Count)"
Write-Host $cleanup
$variants = $all
if (Test-Path $raCfgBak) { Copy-Item $raCfgBak $raCfg -Force }

$lines = @('mGBA 3DS dynarec - Azahar test, ' + (Get-Date -Format 'yyyy-MM-dd HH:mm'),
  'Metroid Fusion, no input (opening intro cutscene, not gameplay), 2400 GBA frames. Work = 3DS CPU ticks per GBA frame as Azahar counts them,',
  'averaged over frames 601-2400 (lower is better). Azahar has no CPU cache model: this is work saved, not real 3DS FPS.', '')
$compare = @{ 's_stock' = $null; 's_v0105' = 's_stock'; 's_interp' = 's_stock'; 's_dyn' = 's_interp'; 's_opt3' = 's_interp'; 's_opt3d' = 's_interp'; 'r_opt3' = 'r_interp';
              'r_stock' = $null; 'r_interp' = 'r_stock'; 'r_dyn' = 'r_interp' }
$speedBase = @{ 's' = 's_stock'; 'r' = 'r_stock' }
foreach ($v in $variants) {
  $dir = Join-Path $keep $v.Id
  $l = $null
  if (Test-Path (Join-Path $dir 'log.txt')) { $l = Select-String -Path (Join-Path $dir 'log.txt') -Pattern '^DONE' | Select-Object -First 1 }
  $t = if ($l) { [double]($l.Line.Split(' ')[4]) } else { $null }
  $v.Ticks = $t
  $jit = ''
  $lf = Join-Path $dir 'log.txt'
  if (Test-Path $lf) { $j = Select-String -Path $lf -Pattern '^jit ' | Select-Object -Last 1; if ($j) { $jit = $j.Line } }
  $dt = Join-Path $dir 'dynarec.txt'
  if (Test-Path $dt) { $jit = 'core: ' + ((Get-Content $dt | Select-Object -Last 1)) }
  $base = $variants | Where-Object { $_.Id -eq $speedBase[$v.Kind] } | Select-Object -First 1
  $pct = if ($t -and $base -and $base.Ticks) { '{0,6:+0.0;-0.0;0.0}% vs stock' -f (100 * ($t - $base.Ticks) / $base.Ticks) } else { '' }
  $pic = ''
  if ($compare[$v.Id]) {
    $a = Frames $dir; $b = Frames (Join-Path $keep $compare[$v.Id]); $same = 0; $n = 0
    foreach ($k in $b.Keys) { $n++; if ($a[$k] -eq $b[$k]) { $same++ } }
    $pic = "frames same as $($compare[$v.Id]): $same/$n"
  }
  if ($t) { $lines += ('{0,-42} {1,10:N0} {2}  {3}  [{4}]' -f $v.Label, $t, $pct, $pic, $jit) }
  else { $lines += ('{0,-42} did not finish  [{1}]' -f $v.Label, $jit) }
}
$lines += @('', $cleanup)
$lines | Set-Content (Join-Path $here 'results.txt')
$lines | ForEach-Object { Write-Host $_ }

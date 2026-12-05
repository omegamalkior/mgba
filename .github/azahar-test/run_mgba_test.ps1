# mGBA 3DS dynarec - speed and picture test in the separate test Azahar.
# Runs Metroid Fusion (no input: the opening intro cutscene plays, not gameplay) for 2400 GBA frames in each test
# build, records 3DS CPU work per frame as Azahar counts it, and checks the saved
# frames against the interpreter / stock builds. Writes results.txt here.
# Never touches the main Azahar (Documents\3DS\Azahar): it only starts and stops
# the test Azahar process it launched itself.
param([string[]]$Only = @())
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$testaz = 'C:\Users\liopa\Documents\ClaudeFiles\3DS Testing\Azahar3DSTest'
$az = Join-Path $testaz 'azahar.exe'
$sd = Join-Path $testaz 'AppData\sdmc'
$rom = Join-Path $sd 'roms\gba\Metroid Fusion.gba'
$keep = Join-Path $here 'test output'
$bin = Join-Path $here 'builds'

Add-Type @'
using System; using System.Runtime.InteropServices;
public static class AzWin {
  public delegate bool EnumProc(IntPtr h, IntPtr l);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc f, IntPtr l);
  [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
  [DllImport("user32.dll")] public static extern bool PostMessage(IntPtr h, uint m, IntPtr w, IntPtr l);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  public static int Close(uint pid) { int n = 0; EnumWindows((h, l) => { uint p; GetWindowThreadProcessId(h, out p); if (p == pid && IsWindowVisible(h)) { PostMessage(h, 0x10, IntPtr.Zero, IntPtr.Zero); n++; } return true; }, IntPtr.Zero); return n; }
}
'@

# Id, label, app, kind (s = standalone, r = RetroArch), dynarec setting, out dir name
$variants = @(
  @{ Id = 's_stock';  Label = 'Standalone stock (master 190a68d)';     App = 'mgba_test_stock.3dsx'; Kind = 's'; Dyn = 1 },
  @{ Id = 's_v0105';  Label = 'Standalone official 0.10.5';           App = 'mgba_test_v0105.3dsx'; Kind = 's'; Dyn = 1 },
  @{ Id = 's_interp'; Label = 'Standalone dynarec build, dynarec OFF'; App = 'mgba_test_dyn.3dsx';   Kind = 's'; Dyn = 0 },
  @{ Id = 's_dyn';    Label = 'Standalone dynarec build, dynarec ON';  App = 'mgba_test_dyn.3dsx';   Kind = 's'; Dyn = 1 },
  @{ Id = 'r_stock';  Label = 'RetroArch stock mGBA core (7a12d6d)';   App = 'ra_test_stock.3dsx';   Kind = 'r'; Dyn = 1; Out = 'test_stock' },
  @{ Id = 'r_interp'; Label = 'RetroArch dynarec core, dynarec OFF';   App = 'ra_test_dyn.3dsx';     Kind = 'r'; Dyn = 0; Out = 'test_dyn' },
  @{ Id = 'r_dyn';    Label = 'RetroArch dynarec core, dynarec ON';    App = 'ra_test_dyn.3dsx';     Kind = 'r'; Dyn = 1; Out = 'test_dyn' }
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
    $c = "[ports.3ds]`nautoload=0`nautosave=0`nthreadedVideo=0`nidleOptimization=remove`nframeskip=0`nmute=0`ndynarec=$($v.Dyn)`n"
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
  $p = Start-Process -FilePath $az -ArgumentList ('"' + $app + '"') -WindowStyle Minimized -PassThru
  $deadline = (Get-Date).AddSeconds(900)
  $line = $null
  while ((Get-Date) -lt $deadline) {
    Start-Sleep -Seconds 2
    if (Test-Path $log) { $line = Select-String -Path $log -Pattern '^DONE' | Select-Object -First 1 }
    if ($line -or $p.HasExited) { break }
  }
  if (-not $p.HasExited) { $null = [AzWin]::Close([uint32]$p.Id); if (-not $p.WaitForExit(15000)) { Stop-Process -Id $p.Id -Force } }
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
$res = @{}
foreach ($v in $run) {
  try { $null = Run-One $v } catch { Write-Host "  ERROR in $($v.Id): $_ at line $($_.InvocationInfo.ScriptLineNumber)" }
}
$variants = $all
if (Test-Path $raCfgBak) { Copy-Item $raCfgBak $raCfg -Force }

$lines = @('mGBA 3DS dynarec - Azahar test, ' + (Get-Date -Format 'yyyy-MM-dd HH:mm'),
  'Metroid Fusion, no input (opening intro cutscene, not gameplay), 2400 GBA frames. Work = 3DS CPU ticks per GBA frame as Azahar counts them,',
  'averaged over frames 601-2400 (lower is better). Azahar has no CPU cache model: this is work saved, not real 3DS FPS.', '')
$compare = @{ 's_stock' = $null; 's_v0105' = 's_stock'; 's_interp' = 's_stock'; 's_dyn' = 's_interp';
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
$lines | Set-Content (Join-Path $here 'results.txt')
$lines | ForEach-Object { Write-Host $_ }

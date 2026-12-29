[CmdletBinding()]
param(
    [switch] $InstallShortcut,
    [switch] $Record,
    [switch] $NoBrowser,
    [string] $Distro = 'Ubuntu'
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$url = 'http://127.0.0.1:18088/'
$log = Join-Path $root 'data\sim_outputs\local-console.log'
$title = 'M20 网页控制台'
if ($Record) { $title = 'M20 录制地图' }
if ($Distro -notmatch '^[a-zA-Z0-9._-]+$') { throw 'WSL 发行版名称无效。' }

if ($InstallShortcut) {
    $desktop = [Environment]::GetFolderPath('DesktopDirectory')
    $path = Join-Path $desktop "$title.lnk"
    $shell = New-Object -ComObject WScript.Shell
    $link = $shell.CreateShortcut($path)
    if ((Test-Path -LiteralPath $path) -and !$link.Arguments.Contains($PSCommandPath)) {
        throw "桌面已有同名快捷方式，未覆盖。$path"
    }
    $link.TargetPath = "$env:SystemRoot\System32\WindowsPowerShell\v1.0\powershell.exe"
    $link.Arguments = '-NoLogo -NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy Bypass -File "{0}" -Distro "{1}"' -f $PSCommandPath, $Distro
    $link.WorkingDirectory = $root
    $link.WindowStyle = 7
    $link.IconLocation = "$env:SystemRoot\System32\shell32.dll,14"
    $link.Description = '打开本地地图和路线编辑，支持按需连接 GOS 录制并用 BIEVR 回环建图'
    if ($Record) {
        $link.Arguments += ' -Record'
        $link.Description = '直接进入控制台的录制视图，查看 BIEVR 实时点云、轨迹与回环结果'
        $link.IconLocation = "$env:SystemRoot\System32\shell32.dll,23"
    }
    $link.Save()
    Write-Output $path
    return
}

function Test-M20LocalConsole {
    $request = [System.Net.HttpWebRequest]::Create($url + 'api/state')
    $request.Proxy = $null
    $request.Timeout = 1300
    $request.ReadWriteTimeout = 1500
    $request.AllowAutoRedirect = $false
    $response = $null
    $reader = $null
    try {
        $response = $request.GetResponse()
        $reader = [System.IO.StreamReader]::new($response.GetResponseStream(), [Text.Encoding]::UTF8)
        $state = $reader.ReadToEnd() | ConvertFrom-Json
    } catch [System.Net.WebException] {
        if (!$_.Exception.Response) { return $false }
        $_.Exception.Response.Close()
        throw '本机 18088 端口的服务未返回控制台状态，请检查占用该端口的程序。'
    } finally {
        if ($reader) { $reader.Dispose() }
        if ($response) { $response.Dispose() }
    }
    if ($state.profile -ne 'mapping-nav' -or $state.online -ne $false) {
        throw '本机 18088 端口运行的不是 M20 离线控制台，已保留原服务。'
    }
    return $true
}

# Keep one WSL process alive independently of the browser and this launcher.
$gate = [Threading.Mutex]::new($false, 'Local\M20LocalConsole18088')
$locked = $false
try {
    try { $locked = $gate.WaitOne(0) }
    catch [Threading.AbandonedMutexException] { $locked = $true }
    if (!$locked) { return }
    if (!(Test-M20LocalConsole)) {
        $wsl = Join-Path $env:SystemRoot 'System32\wsl.exe'
        $arguments = '--distribution {0} --cd "{1}" --exec bash -c "mkdir -p data/sim_outputs && export PYTHONUNBUFFERED=1 M20_DESKTOP_CAPTURE=1 && exec bash scripts/m20_pc.sh demo-stairs 18088 >data/sim_outputs/local-console.log 2>&1"' -f $Distro, $root
        $service = Start-Process -FilePath $wsl -ArgumentList $arguments -WindowStyle Hidden -PassThru
        $deadline = [Diagnostics.Stopwatch]::StartNew()
        do {
            Start-Sleep -Milliseconds 300
            if (Test-M20LocalConsole) { break }
            if ($service.HasExited) { throw "WSL 启动失败，退出码 $($service.ExitCode)。请检查 $Distro 和启动日志。" }
            if ($deadline.Elapsed.TotalSeconds -gt 45) { throw '等待本地控制台超时。请检查 WSL 后重试。' }
        } while ($true)
    }
    $page = if ($Record) { $url + 'record' } else { $url }
    if ($NoBrowser) { Write-Output $page }
    else { Start-Process -FilePath $page }
} catch {
    if ($NoBrowser) { throw }
    Add-Type -AssemblyName System.Windows.Forms
    [void][Windows.Forms.MessageBox]::Show("$($_.Exception.Message)`n`n日志文件 $log", $title, 'OK', 'Error')
    exit 1
} finally {
    if ($locked) { $gate.ReleaseMutex() }
    $gate.Dispose()
}

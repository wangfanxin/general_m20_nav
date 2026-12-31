param(
  [string]$GosHost = $(if ($env:M20_GOS_HOST) { $env:M20_GOS_HOST } else { "10.21.31.104" }),
  [string]$User = $(if ($env:M20_SSH_USER) { $env:M20_SSH_USER } else { "user" })
)
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\m20_network.ps1"
$url = "http://${GosHost}:8090"
function Test-M20Hub {
  try {
    $client = New-Object System.Net.WebClient
    $client.Proxy = $null
    $client.Encoding = [System.Text.Encoding]::UTF8
    $task = $client.DownloadStringTaskAsync([Uri]"$url/api/hub/status")
    if (!$task.Wait(12000)) { return $false }
    return (($task.Result | ConvertFrom-Json).profile -eq 'mapping-nav')
  } catch { return $false } finally { if ($client) { $client.Dispose() } }
}
if (!(Test-M20Hub)) {
  Write-Host "Connecting to GOS $GosHost. Check the built-in hotspot with m20.cmd network."
  $sshOptions = Initialize-M20Ssh
  $ensure = @'
set -e
cd /var/opt/robot/data/fyp_nav_ws
repo=SCAN-Planner-Ros2
if test -d m20-bievr && test -f m20-mapping-nav/$repo/scripts/m20_web_supervisor.py; then
  repo=m20-mapping-nav/$repo
fi
test -f "$repo/scripts/m20_web_supervisor.py"
mkdir -p data/logs
if ! curl -fsS --max-time 15 http://127.0.0.1:8090/api/hub/status >/dev/null; then
  nohup python3 "$repo/scripts/m20_web_supervisor.py" </dev/null >data/logs/hub_8090.log 2>&1 &
  sleep 2
fi
'@
  $encoded = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($ensure -replace "`r`n", "`n")))
  & ssh @sshOptions "$User@$GosHost" "echo $encoded | base64 -d | bash"
  if ($LASTEXITCODE -ne 0 -or !(Test-M20Hub)) {
    throw "Mapping/navigation hub unavailable. Check the hotspot route and deploy the matching GOS build."
  }
}
Start-Process $url

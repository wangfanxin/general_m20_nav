<#
.EXAMPLE
  .\m20.cmd network          # read-only hotspot and default route check
  .\m20.cmd hotspot-route    # elevated, temporary M20 route + dual network
  .\m20.cmd gos status
  .\m20.cmd ssh-gos
  .\m20.cmd ssh-nos
  .\m20.cmd web              # forward the two console ports to localhost
#>
param(
  [Parameter(Position=0)][string]$Action = "help",
  [Parameter(Position=1, ValueFromRemainingArguments=$true)][string[]]$RestArgs,
  [string]$GosHost = $(if ($env:M20_GOS_HOST) { $env:M20_GOS_HOST } else { "10.21.31.104" }),
  [string]$NosHost = $(if ($env:M20_NOS_HOST) { $env:M20_NOS_HOST } else { "10.21.31.106" }),
  [string]$User = $(if ($env:M20_SSH_USER) { $env:M20_SSH_USER } else { "user" })
)
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\m20_network.ps1"
switch ($Action) {
  'network' { Set-M20HotspotRoute; return }
  'hotspot-route' { Set-M20HotspotRoute -Apply; return }
  'help' { Get-Help $MyInvocation.MyCommand.Path -Examples; return }
}
$sshArgs = Initialize-M20Ssh
switch ($Action) {
  'web' { & ssh @sshArgs -o ExitOnForwardFailure=yes -N -L '8090:127.0.0.1:8090' -L '8088:127.0.0.1:8088' "$User@$GosHost" }
  'ssh-gos' { & ssh @sshArgs -t "$User@$GosHost" }
  'ssh-nos' { & ssh @sshArgs -t "$User@$NosHost" }
  'gos' {
    if (!$RestArgs) { $RestArgs = @('status') }
    foreach ($arg in $RestArgs) {
      if ($arg -notmatch '^[a-zA-Z0-9_./,:=+-]+$') { throw 'Use simple file names or use ssh-gos.' }
    }
    if ($RestArgs[0] -in @('shell', 'route-record')) { $sshArgs += '-t' }
    $select = 'set -e; cd /var/opt/robot/data/fyp_nav_ws; if test -d m20-bievr && test -f m20-mapping-nav/SCAN-Planner-Ros2/scripts/m20_gos.sh; then cd m20-mapping-nav; fi; cd SCAN-Planner-Ros2'
    & ssh @sshArgs "$User@$GosHost" "$select && ./scripts/m20_gos.sh $($RestArgs -join ' ')"
  }
  'nos-stop' { & ssh @sshArgs -t "$User@$NosHost" 'sudo systemctl stop planner.service' }
  'nos-start' { & ssh @sshArgs -t "$User@$NosHost" 'sudo systemctl start planner.service' }
  default { throw "Unknown command: $Action" }
}
exit $LASTEXITCODE

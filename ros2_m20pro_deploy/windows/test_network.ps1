# Exercise the actual route selection logic using in-memory Windows adapter data.
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot\m20_network.ps1"
$script:routes = @()
$script:changes = @()
function Get-NetIPInterface { @([pscustomobject]@{ InterfaceIndex = 54 },[pscustomobject]@{ InterfaceIndex = 8 }) }
function Get-NetIPAddress { $script:addresses }
function Get-NetRoute { $script:routes }
function New-NetRoute {
    param($InterfaceIndex, $NextHop, $DestinationPrefix, $PolicyStore)
    $script:changes += "add $DestinationPrefix $NextHop $InterfaceIndex $PolicyStore"
}
function Set-NetRoute {
    param($InterfaceIndex, $NextHop, $DestinationPrefix, $PolicyStore, $RouteMetric)
    $script:changes += "metric $DestinationPrefix $NextHop $InterfaceIndex $PolicyStore $RouteMetric"
}
function Test-M20Plan {
    param([string]$Expected)
    if (($script:changes -join ',') -ne $Expected) { throw "Unexpected plan: $script:changes" }
    $script:changes = @()
}
$script:addresses = @()
Set-M20HotspotRoute -Gateway '10.21.41.1' -RobotNetwork '10.21.31.0/24'
Test-M20Plan ''
$script:addresses = @([pscustomobject]@{InterfaceIndex=54;IPAddress='10.21.41.55';InterfaceAlias='test'})
$script:routes = @([pscustomobject]@{DestinationPrefix='0.0.0.0/0';NextHop='10.21.41.1';InterfaceIndex=54;RouteMetric=0;InterfaceMetric=15})
$options = @{Gateway='10.21.41.1'; RobotNetwork='10.21.31.0/24'}
Set-M20HotspotRoute @options -Apply
Test-M20Plan 'add 10.21.31.0/24 10.21.41.1 54 ActiveStore'
$script:routes += [pscustomobject]@{DestinationPrefix='0.0.0.0/0';NextHop='192.168.6.1';InterfaceIndex=8;RouteMetric=5;InterfaceMetric=35}
Set-M20HotspotRoute @options
Test-M20Plan ''
Set-M20HotspotRoute @options -Apply
Test-M20Plan 'add 10.21.31.0/24 10.21.41.1 54 ActiveStore,metric 0.0.0.0/0 10.21.41.1 54 ActiveStore 140'
$script:routes[0].RouteMetric=140
$script:routes += [pscustomobject]@{DestinationPrefix='10.21.31.0/24';NextHop='10.21.41.1';InterfaceIndex=54}
Set-M20HotspotRoute @options -Apply
Test-M20Plan ''
$script:routes[-1].InterfaceIndex=8
try {
    Set-M20HotspotRoute @options -Apply
    throw 'Expected conflict'
} catch { if ($_.Exception.Message -notmatch 'Conflicting route') { throw } }
Test-M20Plan ''
Write-Host 'OK: missing adapter, hotspot, check-only, dual network, idempotence, conflict'

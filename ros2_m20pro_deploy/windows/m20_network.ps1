# Used by the Windows client. Only -Apply can change routes, never persistent ones.
function Set-M20HotspotRoute {
    [CmdletBinding(SupportsShouldProcess)]
    param(
        [switch]$Apply,
        [ipaddress]$Gateway = $(if ($env:M20_GATEWAY) { $env:M20_GATEWAY } else { '10.21.41.1' }),
        [string]$RobotNetwork = $(if ($env:M20_ROBOT_NETWORK) { $env:M20_ROBOT_NETWORK } else { '10.21.31.0/24' }),
        [int]$InterfaceIndex = 0
    )
    $ErrorActionPreference = 'Stop'
    $via = $Gateway.IPAddressToString
    if ($Gateway.AddressFamily -ne 'InterNetwork' -or $RobotNetwork -notmatch '^([0-9]{1,3}\.){3}0/24$') {
        throw 'Specify an IPv4 gateway and an IPv4 /24 robot network.'
    }
    $subnet = [ipaddress]($RobotNetwork.Split('/')[0])
    $prefix = $via.Substring(0, $via.LastIndexOf('.') + 1)
    $adapters = @(Get-NetIPInterface -AddressFamily IPv4 -ConnectionState Connected)
    $addresses = @(Get-NetIPAddress -AddressFamily IPv4 -AddressState Preferred | Where-Object {
        $_.IPAddress.StartsWith($prefix) -and $_.IPAddress -ne $via -and
        $_.InterfaceIndex -in $adapters.InterfaceIndex -and (!$InterfaceIndex -or $_.InterfaceIndex -eq $InterfaceIndex)
    })
    if ($addresses.Count -ne 1) {
        Write-Warning "Expected one connected interface on $($prefix)x. Connect to the M20 hotspot or check M20_GATEWAY."
        if ($Apply) { throw 'No unique M20 interface. No changes made.' }
        return
    }
    $index = $addresses[0].InterfaceIndex
    Write-Host "Robot link: $($addresses[0].InterfaceAlias) (ifIndex $index), $($addresses[0].IPAddress) via $via"
    $routes = @(Get-NetRoute -AddressFamily IPv4 -PolicyStore ActiveStore)
    $existing = @($routes | Where-Object DestinationPrefix -eq $RobotNetwork)
    if ($existing | Where-Object { $_.InterfaceIndex -ne $index -or $_.NextHop -ne $via }) {
        throw "Conflicting route for $RobotNetwork. No changes made."
    }
    $defaults = @($routes | Where-Object { $_.DestinationPrefix -eq '0.0.0.0/0' -and $_.InterfaceIndex -in $adapters.InterfaceIndex })
    $other = @($defaults | Where-Object InterfaceIndex -ne $index | Sort-Object { [int]$_.RouteMetric + $_.InterfaceMetric })
    $dog = @($defaults | Where-Object { $_.InterfaceIndex -eq $index -and $_.NextHop -eq $via })
    if (!$Apply) { Write-Host 'Check only. To apply, run elevated: m20.cmd hotspot-route' }
    if ($existing.Count -eq 0) {
        Write-Host "Missing route: $RobotNetwork via $via on ifIndex $index"
        if ($Apply -and $PSCmdlet.ShouldProcess($RobotNetwork, 'Add temporary M20 route')) {
            New-NetRoute -DestinationPrefix $RobotNetwork -NextHop $via -InterfaceIndex $index -RouteMetric 5 -PolicyStore ActiveStore | Out-Null
        }
    } else { Write-Host "Robot route already present: $RobotNetwork" }
    if (!$other.Count) {
        Write-Warning 'No other IPv4 default route. Use phone USB tethering, Ethernet or another Wi-Fi adapter for Internet.'
        return
    }
    $best = $other[0]
    Write-Host "Other default route: $($best.InterfaceAlias) via $($best.NextHop). Internet access is not verified."
    if ($dog.Count -eq 1 -and ([int]$dog[0].RouteMetric + $dog[0].InterfaceMetric) -le ([int]$best.RouteMetric + $best.InterfaceMetric)) {
        $metric = [int]$best.RouteMetric + $best.InterfaceMetric + 100
        if ($metric -gt 65535) { throw 'Cannot choose a higher metric. Check routing manually.' }
        Write-Host "M20 default route metric: $($dog[0].RouteMetric) -> $metric"
        if ($Apply -and $PSCmdlet.ShouldProcess($via, 'Lower priority of only the M20 default route')) {
            Set-NetRoute -DestinationPrefix '0.0.0.0/0' -NextHop $via -InterfaceIndex $index -RouteMetric $metric -PolicyStore ActiveStore -Confirm:$false
        }
    }
}

function Initialize-M20Ssh {
    # Prefer the local OpenSSH configuration or interactive password prompt.
    if ($env:M20_SSH_PASS) {
        $env:SSH_ASKPASS = Join-Path $PSScriptRoot 'm20_askpass.cmd'
        $env:SSH_ASKPASS_REQUIRE = 'force'
        $env:DISPLAY = '1'
    }
    return @('-o', 'StrictHostKeyChecking=accept-new', '-o', 'ServerAliveInterval=15', '-o', 'ConnectTimeout=8')
}

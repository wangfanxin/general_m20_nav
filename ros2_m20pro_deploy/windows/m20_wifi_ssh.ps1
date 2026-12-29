# OpenSSH ProxyCommand for the built-in M20 hotspot. Only this connection
# uses Wi-Fi. The machine-wide routes and Internet connection stay unchanged.
param(
  [Parameter(Mandatory)][ipaddress]$RobotHost,
  [ipaddress]$Gateway = '10.21.41.1'
)
$ErrorActionPreference = 'Stop'
$prefix = $Gateway.IPAddressToString -replace '\.\d+$', '.'
$addresses = @(Get-NetIPAddress -AddressFamily IPv4 -AddressState Preferred |
  Where-Object { $_.IPAddress.StartsWith($prefix) -and $_.IPAddress -ne $Gateway.IPAddressToString })
if ($addresses.Count -ne 1) { throw "Connect to the M20 Wi-Fi first." }
$adapter = $addresses[0]
$socket = [Net.Sockets.Socket]::new('InterNetwork','Stream','Tcp')
try {
  # IP_UNICAST_IF (31) takes an IPv4 interface index in network byte order.
  $index = [Net.IPAddress]::HostToNetworkOrder([int]$adapter.InterfaceIndex)
  $socket.SetSocketOption([Net.Sockets.SocketOptionLevel]::IP, [Net.Sockets.SocketOptionName]31, $index)
  $socket.Bind([Net.IPEndPoint]::new([Net.IPAddress]::Parse($adapter.IPAddress), 0))
  $pending = $socket.BeginConnect($RobotHost, 22, $null, $null)
  if (!$pending.AsyncWaitHandle.WaitOne(6000)) { throw "M20 SSH connection timed out." }
  $socket.EndConnect($pending)
  $stream = [Net.Sockets.NetworkStream]::new($socket, $true)
  $send = [Console]::OpenStandardInput().CopyToAsync($stream)
  $receive = $stream.CopyToAsync([Console]::OpenStandardOutput())
  $done = [Threading.Tasks.Task]::WaitAny(@($send, $receive))
  if ($done -eq 0) {
    $socket.Shutdown([Net.Sockets.SocketShutdown]::Send)
    $null = $receive.Wait(3000)
  }
} finally {
  $socket.Dispose()
}

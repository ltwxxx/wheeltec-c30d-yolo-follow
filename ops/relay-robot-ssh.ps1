# Windows owns the interface index of a link-local address resolved via mDNS.
# Bridge stdio for SSH ProxyCommand. Authentication and forwarding stay in WSL.
param(
    [Parameter(Mandatory)][System.Net.IPAddress]$Address,
    [Parameter(Mandatory)][int]$InterfaceIndex
)

$ErrorActionPreference = 'Stop'
if (-not $Address.IsIPv6LinkLocal -or $InterfaceIndex -le 0) {
    throw 'Expected a scoped IPv6 link-local robot address.'
}
$Address.ScopeId = $InterfaceIndex
$client = [System.Net.Sockets.TcpClient]::new($Address.AddressFamily)
try {
    if (-not $client.ConnectAsync($Address, 22).Wait(3000)) {
        throw 'Robot SSH connection timed out.'
    }
    $client.NoDelay = $true
    $stream = $client.GetStream()
    $outbound = [Console]::OpenStandardInput().CopyToAsync($stream)
    $inbound = $stream.CopyToAsync([Console]::OpenStandardOutput())
    $null = [System.Threading.Tasks.Task]::WaitAny($outbound, $inbound)
} finally {
    $client.Dispose()
}

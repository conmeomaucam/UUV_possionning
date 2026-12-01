Add-Type -AssemblyName System.IO.Compression

$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
$offset = 128
$count = 0

while ($offset -lt $bytes.Length -and $count -lt 35) {
    $dataType = [System.BitConverter]::ToUInt32($bytes, $offset)
    $numBytes = [System.BitConverter]::ToUInt32($bytes, $offset + 4)
    $tagSize = 8
    if (($dataType -shr 16) -ne 0) {
        $numBytes = $dataType -shr 16
        $dataType = $dataType -band 0xFFFF
        $tagSize = 4
    }
    
    if ($dataType -eq 15) {
        try {
            # Skip 2 byte zlib header and 4 byte adler32
            $startPos = [int]($offset + $tagSize + 2)
            $len = [int]($numBytes - 6)
            $memIn = New-Object System.IO.MemoryStream($bytes, $startPos, $len)
            $deflate = New-Object System.IO.Compression.DeflateStream($memIn, [System.IO.Compression.CompressionMode]::Decompress)
            $memOut = New-Object System.IO.MemoryStream
            $deflate.CopyTo($memOut)
            $d = $memOut.ToArray()
            
            # Extract printable ASCII chars
            $chars = foreach ($b in $d) { if ($b -ge 32 -and $b -le 126) { [char]$b } else { ' ' } }
            $text = (-join $chars)
            $words = [regex]::Matches($text, '[a-zA-Z_][a-zA-Z0-9_]{2,}') | ForEach-Object { $_.Value }
            $meaningful = $words | Where-Object { $_.Length -gt 2 -and $_ -notmatch '^(MATLAB|Double|Single)$' } | Select-Object -Unique
            Write-Host "Var: $($meaningful -join ', ')"
            $count++
        } catch {
            Write-Host "Error decomp at offset $offset : $_"
        }
    }
    $offset += $tagSize + $numBytes
    if (($numBytes % 8) -ne 0) { $offset += 8 - ($numBytes % 8) }
}

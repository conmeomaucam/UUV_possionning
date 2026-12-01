Add-Type -AssemblyName System.IO.Compression

$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
# Skip 128-byte header
$offset = 128
Write-Host "File size: $($bytes.Length) bytes"

while ($offset -lt $bytes.Length) {
    if ($offset + 8 -gt $bytes.Length) { break }
    $dataType = [System.BitConverter]::ToUInt32($bytes, $offset)
    $numBytes = [System.BitConverter]::ToUInt32($bytes, $offset + 4)
    
    # Check if small data element
    if (($dataType -shr 16) -ne 0) {
        $numBytes = $dataType -shr 16
        $dataType = $dataType -band 0xFFFF
        $tagSize = 4
    } else {
        $tagSize = 8
    }

    # dataType 14 is miMATRIX
    # dataType 15 is miCOMPRESSED
    if ($dataType -eq 15) {
        # Decompress zlib stream
        try {
            # zlib header is 2 bytes (usually 0x78 0x9C or 0x78 0xDA)
            $memIn = New-Object System.IO.MemoryStream($bytes, $offset + $tagSize + 2, $numBytes - 2)
            $deflate = New-Object System.IO.Compression.DeflateStream($memIn, [System.IO.Compression.CompressionMode]::Decompress)
            $memOut = New-Object System.IO.MemoryStream
            $deflate.CopyTo($memOut)
            $decompBytes = $memOut.ToArray()
            
            # The decompressed data is a miMATRIX (type 14)
            # Find ASCII variable name in decompBytes
            # Look for printable strings > 2 chars
            $str = [System.Text.Encoding]::ASCII.GetString($decompBytes)
            $matches = [regex]::Matches($str, '[a-zA-Z_][a-zA-Z0-9_]{2,30}')
            $names = @()
            foreach ($m in $matches) {
                if ($m.Value -notmatch '^(MATLAB|Simulink|Double|Single|Int|UInt)$') {
                    $names += $m.Value
                }
            }
            if ($names.Count -gt 0) {
                Write-Host "Offset $offset : Var names -> $($names -join ', ')"
            }
        } catch {
            # Write-Host "Decompress failed at $offset"
        }
    }
    $offset += $tagSize + $numBytes
    # 8-byte alignment
    if (($numBytes % 8) -ne 0) {
        $offset += 8 - ($numBytes % 8)
    }
}


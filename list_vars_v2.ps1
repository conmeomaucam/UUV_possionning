Add-Type -AssemblyName System.IO.Compression

$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
$offset = [int64]128
$count = 0

while ($offset -lt $bytes.Length -and $count -lt 60) {
    if ($offset + 8 -gt $bytes.Length) { break }
    $dataType = [System.BitConverter]::ToUInt32($bytes, [int]$offset)
    $numBytes = [System.BitConverter]::ToUInt32($bytes, [int]($offset + 4))
    
    # Check if this looks like a valid element (type 14 or 15)
    if ($dataType -ne 14 -and $dataType -ne 15) {
        # Try aligned offset
        $rem = $offset % 8
        if ($rem -ne 0) {
            $offset += (8 - $rem)
            $dataType = [System.BitConverter]::ToUInt32($bytes, [int]$offset)
            $numBytes = [System.BitConverter]::ToUInt32($bytes, [int]($offset + 4))
        }
    }
    
    if ($dataType -ne 14 -and $dataType -ne 15) {
        # Search for next 0x0000000F or 0x0000000E
        $found = $false
        for ($s = $offset; $s -lt [Math]::Min($offset + 1024, $bytes.Length - 8); $s += 4) {
            $dt = [System.BitConverter]::ToUInt32($bytes, [int]$s)
            if ($dt -eq 14 -or $dt -eq 15) {
                $offset = $s
                $dataType = $dt
                $numBytes = [System.BitConverter]::ToUInt32($bytes, [int]($offset + 4))
                $found = $true
                break
            }
        }
        if (-not $found) { break }
    }
    
    $tagSize = 8
    if (($dataType -shr 16) -ne 0) {
        $numBytes = $dataType -shr 16
        $dataType = $dataType -band 0xFFFF
        $tagSize = 4
    }
    
    if ($dataType -eq 15) {
        try {
            $startPos = [int]($offset + $tagSize + 2)
            $len = [int]($numBytes - 6)
            $memIn = New-Object System.IO.MemoryStream($bytes, $startPos, $len)
            $deflate = New-Object System.IO.Compression.DeflateStream($memIn, [System.IO.Compression.CompressionMode]::Decompress)
            $memOut = New-Object System.IO.MemoryStream
            $deflate.CopyTo($memOut)
            $d = $memOut.ToArray()
            
            $chars = foreach ($b in $d) { if (($b -ge 65 -and $b -le 90) -or ($b -ge 97 -and $b -le 122) -or ($b -ge 48 -and $b -le 57) -or $b -eq 95) { [char]$b } else { ' ' } }
            $text = (-join $chars)
            $words = $text -split '\s+' | Where-Object { $_.Length -ge 3 -and $_ -notmatch '^(MATLAB|Double|Single|Matrix|Logical)$' } | Select-Object -Unique
            Write-Host ("[{0:D2}] Offset {1} (size {2}): {3}" -f $count, $offset, $numBytes, ($words -join ', '))
            $count++
        } catch {
            Write-Host "Err: $_"
        }
    }
    $offset += ($tagSize + $numBytes)
}


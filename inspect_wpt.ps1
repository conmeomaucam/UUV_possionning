Add-Type -AssemblyName System.IO.Compression

$bytes = [System.IO.File]::ReadAllBytes("C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\ket_qua_kich_ban_2.mat")
$offset = 246
$dataType = [System.BitConverter]::ToUInt32($bytes, $offset)
$numBytes = [System.BitConverter]::ToUInt32($bytes, $offset + 4)

$startPos = [int]($offset + 8 + 2)
$len = [int]($numBytes - 6)
$memIn = New-Object System.IO.MemoryStream($bytes, $startPos, $len)
$deflate = New-Object System.IO.Compression.DeflateStream($memIn, [System.IO.Compression.CompressionMode]::Decompress)
$memOut = New-Object System.IO.MemoryStream
$deflate.CopyTo($memOut)
$d = $memOut.ToArray()

# In decompressed miMATRIX:
Write-Host "Decompressed size: $($d.Length) bytes"
# Let's search for doubles in $d
# Read doubles
for ($i = 0; $i -lt ($d.Length - 8); $i += 8) {
    $val = [System.BitConverter]::ToDouble($d, $i)
    if (-not [Double]::IsNaN($val) -and -not [Double]::IsInfinity($val) -and [Math]::Abs($val) -gt 0.1 -and [Math]::Abs($val) -lt 10000.0) {
        Write-Host ("Idx {0}: {1}" -f $i, $val)
    }
}


Add-Type -AssemblyName System.IO.Compression.FileSystem

$slxPath = "C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\TEST\remus100_esekf_integrated.slx"
if (Test-Path $slxPath) {
    $zip = [System.IO.Compression.ZipFile]::OpenRead($slxPath)
    Write-Output "=== remus100_esekf_integrated.slx entries ==="
    foreach ($entry in $zip.Entries | Select-Object -First 10) {
        Write-Output $entry.FullName
    }
    $zip.Dispose()
} else {
    Write-Output "File not found"
}


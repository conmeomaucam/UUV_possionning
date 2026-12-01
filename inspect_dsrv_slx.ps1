Add-Type -AssemblyName System.IO.Compression.FileSystem

$slxPath = "C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\AUV_simulation\MSS\SIMULINK\mssSimulinkDemos\demoDSRVdepthControl.slx"
if (Test-Path $slxPath) {
    $zip = [System.IO.Compression.ZipFile]::OpenRead($slxPath)
    Write-Output "=== demoDSRVdepthControl.slx entries ==="
    foreach ($entry in $zip.Entries | Select-Object -First 15) {
        Write-Output $entry.FullName
    }
    $zip.Dispose()
} else {
    Write-Output "File not found"
}


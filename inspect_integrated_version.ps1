Add-Type -AssemblyName System.IO.Compression.FileSystem

$slxPath = "C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\TEST\remus100_esekf_integrated.slx"
$zip = [System.IO.Compression.ZipFile]::OpenRead($slxPath)

$entry = $zip.GetEntry("metadata/coreProperties.xml")
if ($entry) {
    $reader = [System.IO.StreamReader]::new($entry.Open(), [System.Text.Encoding]::UTF8)
    $text = $reader.ReadToEnd()
    $reader.Dispose()
    Write-Output $text
}
$zip.Dispose()


$cutoff = (Get-Date).AddMinutes(-30)
Get-ChildItem -Path "C:\Users\Thinkpad\.gemini\antigravity\brain\bf443ad4-a13d-4e6e-9ec4-f7394cf341e3" -Recurse -Include *.png,*.jpg | 
    Where-Object { $_.LastWriteTime -ge $cutoff } | 
    Select-Object FullName, Length, LastWriteTime


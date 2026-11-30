$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
try {
 & "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /codepage:65001 /target:winexe /out:erge.exe /reference:System.Windows.Forms.dll /reference:System.Drawing.dll CalAbApp.cs
 if($LASTEXITCODE -ne 0){throw 'Compile failed'}
} finally {Pop-Location}

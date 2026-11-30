$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
try {
 & "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:winexe /codepage:65001 /out:dage.exe /reference:System.Windows.Forms.dll /reference:System.Drawing.dll DageApp.cs
 if($LASTEXITCODE -ne 0){throw 'Compile failed'}
} finally {Pop-Location}

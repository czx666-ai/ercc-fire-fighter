[CmdletBinding()]
param(
    [switch]$Check,
    [switch]$BurnToolsOnly,
    [string]$ToolsRoot = (Join-Path $env:LOCALAPPDATA 'ERCC-Fire-Fighter'),
    [string]$SdccInstaller
)

$ErrorActionPreference = 'Stop'
$env:PSModulePath = "$(Join-Path $PSHOME 'Modules');$env:PSModulePath"
$releaseUrl = 'https://github.com/czx666-ai/ercc-fire-fighter/releases/download/windows-tools-v1'
$burnHash = 'E42614942E2FE909383DCFCE75A15C51A8B45CAB17AE09BDCFE44A70365AE0A8'
$sdccHash = 'E2983AFF565C2853AFA7A9312C5E42B9AF7C1F045AF809E62B23FB8C17EB9E45'
$sdccName = 'sdcc-4.3.0-x64-setup.exe'
$sdccUrl = "https://downloads.sourceforge.net/project/sdcc/sdcc-win64/4.3.0/$sdccName"
$msysRoot = Join-Path $env:SystemDrive 'msys64'

function Find-App([string]$Name) {
    Get-Command "$Name.exe" -CommandType Application -All -ErrorAction SilentlyContinue |
        Where-Object { $Name -ne 'python' -or $_.Source -notlike '*\Microsoft\WindowsApps\python.exe' } |
        Select-Object -First 1 -ExpandProperty Source
}

function Invoke-App([string]$File, [string[]]$Arguments) {
    & $File @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "$File exited with code $LASTEXITCODE."
    }
}

function Add-ProcessPaths([string[]]$Directories) {
    $directories = @($Directories | Where-Object { $_ -and (Test-Path -LiteralPath $_ -PathType Container) })
    $env:Path = (@($directories + ($env:Path -split ';')) |
        Where-Object { $_ } | Select-Object -Unique) -join ';'
}

function Refresh-ProcessPaths {
    $userPath = [Environment]::GetEnvironmentVariable('Path', 'User')
    $machinePath = [Environment]::GetEnvironmentVariable('Path', 'Machine')
    $env:Path = [Environment]::ExpandEnvironmentVariables("$machinePath;$userPath;$env:Path")
    Add-ProcessPaths @(
        (Join-Path $env:ProgramFiles 'Git\cmd'),
        (Join-Path $env:LOCALAPPDATA 'Programs\Git\cmd'),
        (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python313'),
        (Join-Path $env:ProgramFiles 'Python313'),
        (Join-Path $msysRoot 'ucrt64\bin'),
        (Join-Path $msysRoot 'mingw64\bin')
    )
}

function Install-WinGetPackage([string]$Id) {
    $winget = Find-App 'winget'
    if (!$winget) {
        throw 'WinGet is missing. Install Microsoft App Installer (https://aka.ms/getwinget), then rerun setup.'
    }
    Invoke-App $winget @(
        'install', '--id', $Id, '--exact', '--source', 'winget', '--silent',
        '--accept-source-agreements', '--accept-package-agreements', '--disable-interactivity'
    )
    Refresh-ProcessPaths
}

function Assert-Hash([string]$File, [string]$Hash) {
    if (!(Test-Path -LiteralPath $File -PathType Leaf) -or
        (Get-FileHash -LiteralPath $File -Algorithm SHA256).Hash -ne $Hash) {
        throw "Missing file or unexpected SHA-256: $File"
    }
}

function Receive-File([string]$Url, [string]$File, [string]$Hash) {
    Write-Host "Downloading $Url"
    $ProgressPreference = 'SilentlyContinue'
    Invoke-WebRequest -Uri $Url -OutFile $File -UseBasicParsing -TimeoutSec 900
    Assert-Hash $File $Hash
}

function Test-BurnFiles([string]$Directory) {
    Assert-Hash (Join-Path $Directory 'zadig-2.9.exe') '4ECAA95DF3DA3621486A043AEF8B3050B8BAFE7C901402871E816229EF82039B'
    Assert-Hash (Join-Path $Directory 'progisp1.72\progisp.exe') '533DD3CCC2A4F1D9779A2C91711930B135D52D97D1750DB98433B4144B11CE9D'
    if (!(Test-Path -LiteralPath (Join-Path $Directory 'progisp1.72\eng\AT89S52.xml') -PathType Leaf)) {
        throw "ProgISP chip definitions are missing from $Directory."
    }
}

function Install-BurnTools {
    if (!(Test-Path -LiteralPath $burnRoot)) {
        if ($Check) { throw 'Programming tools are missing. Rerun setup without -Check.' }
        $staging = Join-Path $ToolsRoot ("burn-tools-" + [Guid]::NewGuid().ToString('N'))
        New-Item -ItemType Directory -Path $staging -Force | Out-Null
        $archive = Join-Path $PSScriptRoot 'burn-tools.zip'
        try {
            if (Test-Path -LiteralPath $archive -PathType Leaf) {
                Assert-Hash $archive $burnHash
            } else {
                $archive = Join-Path $staging 'burn-tools.zip'
                Receive-File "$releaseUrl/burn-tools.zip" $archive $burnHash
            }
            $files = Join-Path $staging 'files'
            Expand-Archive -LiteralPath $archive -DestinationPath $files
            Expand-Archive -LiteralPath (Join-Path $files 'progisp-1.72-original.zip') -DestinationPath $files
            Test-BurnFiles $files
            Move-Item -LiteralPath $files -Destination $burnRoot
        } finally {
            $resolved = (Resolve-Path -LiteralPath $staging).Path
            $root = (Resolve-Path -LiteralPath $ToolsRoot).Path.TrimEnd('\')
            if ((Split-Path -Parent $resolved).TrimEnd('\') -eq $root) {
                Remove-Item -LiteralPath $resolved -Recurse -Force
            }
        }
    }
    Test-BurnFiles $burnRoot
    Write-Host "ProgISP: $(Join-Path $burnRoot 'progisp1.72\progisp.exe')"
    Write-Host "Zadig:   $(Join-Path $burnRoot 'zadig-2.9.exe')"
}

function Find-Python {
    $python = Find-App 'python'
    if ($python) {
        & $python -c 'import sys; raise SystemExit(sys.version_info < (3, 10))'
        if ($LASTEXITCODE -eq 0) { return $python }
    }
}

function Find-SdccBin {
    $sdcc = Find-App 'sdcc'
    $candidates = @((Join-Path $sdccRoot 'bin'), (Join-Path $env:ProgramFiles 'SDCC\bin'))
    if ($sdcc) { $candidates += Split-Path -Parent $sdcc }
    foreach ($bin in ($candidates | Select-Object -Unique)) {
        $compiler = Join-Path $bin 'sdcc.exe'
        if ((Test-Path -LiteralPath $compiler -PathType Leaf) -and
            (Test-Path -LiteralPath (Join-Path $bin 'packihx.exe') -PathType Leaf) -and
            ((& $compiler --version | Select-Object -First 1) -match '\b4\.3\.0\b')) {
            return $bin
        }
    }
}

function Install-Sdcc {
    $installer = $SdccInstaller
    $temporary = !$installer
    if ($temporary) {
        $installer = Join-Path $ToolsRoot ("sdcc-download-" + [Guid]::NewGuid().ToString('N') + '.exe')
    }
    try {
        if ($temporary) {
            Receive-File $sdccUrl $installer $sdccHash
        } else {
            $installer = (Resolve-Path -LiteralPath $installer).Path
            Assert-Hash $installer $sdccHash
        }
        # NSIS requires /D to be last and its path must be unquoted.
        $process = Start-Process -FilePath $installer -ArgumentList "/S /D=$sdccRoot" -WindowStyle Hidden -Wait -PassThru
        if ($process.ExitCode -ne 0) { throw "SDCC installer exited with code $($process.ExitCode)." }
    } finally {
        if ($temporary -and (Test-Path -LiteralPath $installer -PathType Leaf)) {
            Remove-Item -LiteralPath $installer -Force
        }
    }
}

function Install-Gcc {
    $bash = Join-Path $msysRoot 'usr\bin\bash.exe'
    if (!(Test-Path -LiteralPath $bash -PathType Leaf)) {
        Install-WinGetPackage 'MSYS2.MSYS2'
    }
    if (!(Test-Path -LiteralPath $bash -PathType Leaf)) {
        throw "Cannot locate MSYS2 at $msysRoot."
    }
    $previousMsystem = $env:MSYSTEM
    $env:MSYSTEM = 'UCRT64'
    try {
        # Core MSYS2 updates can close the first shell. Retry in a fresh process.
        $updated = $false
        for ($attempt = 0; $attempt -lt 3 -and !$updated; $attempt++) {
            & $bash --login -c 'pacman -Syu --noconfirm'
            $updated = $LASTEXITCODE -eq 0
        }
        if (!$updated) { throw 'MSYS2 update failed.' }
        Invoke-App $bash @('--login', '-c', 'pacman -S --needed --noconfirm mingw-w64-ucrt-x86_64-gcc')
    } finally {
        $env:MSYSTEM = $previousMsystem
    }
    Refresh-ProcessPaths
}

$cpu = $env:PROCESSOR_ARCHITEW6432
if (!$cpu) { $cpu = $env:PROCESSOR_ARCHITECTURE }
if ($cpu -ne 'AMD64') { throw 'This setup targets x64 Windows.' }
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
$ToolsRoot = [IO.Path]::GetFullPath($ToolsRoot)
$burnRoot = Join-Path $ToolsRoot 'burn-tools-v1'
$sdccRoot = Join-Path $ToolsRoot 'sdcc-4.3.0'
Install-BurnTools
if (!$BurnToolsOnly) {
    Refresh-ProcessPaths
    if (!$Check) {
        if (!(Find-App 'git')) { Install-WinGetPackage 'Git.Git' }
        if (!(Find-Python)) { Install-WinGetPackage 'Python.Python.3.13' }
        if (!(Find-SdccBin)) { Install-Sdcc }
        if (!(Find-App 'gcc')) { Install-Gcc }
    }

    $git = Find-App 'git'
    $python = Find-Python
    $sdccBin = Find-SdccBin
    $gcc = Find-App 'gcc'
    $csc = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
    if (!$git -or !$python -or !$sdccBin -or !$gcc -or !(Test-Path -LiteralPath $csc -PathType Leaf)) {
        throw 'A build dependency is missing. Required: Git, Python 3.10+, SDCC 4.3.0/packihx, GCC and Windows .NET Framework 4.x.'
    }
    # GCC subprocesses must find the matching MinGW runtime DLLs before SDCC's.
    $toolPaths = @((Split-Path -Parent $python), (Split-Path -Parent $gcc), $sdccBin, (Split-Path -Parent $git))
    Add-ProcessPaths $toolPaths
    Invoke-App $git @('--version')
    Invoke-App $python @('--version')
    Invoke-App (Join-Path $sdccBin 'sdcc.exe') @('--version')
    Invoke-App $gcc @('-dumpfullversion')
    Write-Host "PackIHX: $(Join-Path $sdccBin 'packihx.exe')"
    Write-Host "C# compiler: $csc"

    if (!$Check) {
        $existing = [Environment]::GetEnvironmentVariable('Path', 'User') -split ';'
        $updated = ($toolPaths + $existing | Where-Object { $_ } | Select-Object -Unique) -join ';'
        [Environment]::SetEnvironmentVariable('Path', $updated, 'User')
    }
}
Write-Host 'Ready. See AGENTS.md and docs/windows-setup.md for build and USB programming steps.'

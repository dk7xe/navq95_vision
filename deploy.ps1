# Copies this repository to the board and runs the installer (run on the Windows host).
#   .\deploy.ps1                       install on user@compcom08
#   .\deploy.ps1 -SetupKey             first add your SSH public key to the board
#   .\deploy.ps1 -Action status        status | install | uninstall
param(
    [string]$Board = "compcom08",
    [string]$User = "user",
    [ValidateSet("install", "status", "uninstall")]
    [string]$Action = "install",
    [switch]$SetupKey
)

$ErrorActionPreference = "Stop"
# Keep a byte order mark out of anything piped to ssh.
$OutputEncoding = New-Object System.Text.ASCIIEncoding
$target = "$User@$Board"

function Assert-Exit($step) {
    if ($LASTEXITCODE -ne 0) { throw "$step failed (exit code $LASTEXITCODE)" }
}

if ($SetupKey) {
    $pub = "$env:USERPROFILE\.ssh\id_ed25519.pub"
    if (-not (Test-Path $pub)) { throw "No key at $pub. Create one with: ssh-keygen -t ed25519" }
    Get-Content $pub | ssh $target "umask 077; mkdir -p ~/.ssh; tr -d '\r' >> ~/.ssh/authorized_keys; sort -u -o ~/.ssh/authorized_keys ~/.ssh/authorized_keys"
    Assert-Exit "Adding the SSH key"
}

ssh $target "mkdir -p ~/navq95_vision"
Assert-Exit "Creating the folder on the board"

$items = "install.sh", "modules", "files", "src" | ForEach-Object { Join-Path $PSScriptRoot $_ }
scp -r $items "${target}:navq95_vision/"
Assert-Exit "Copying files"

# -t: sudo needs a terminal to ask for the password.
ssh -t $target "bash ~/navq95_vision/install.sh $Action"
Assert-Exit "Installer"

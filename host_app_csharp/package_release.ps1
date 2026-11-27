$ErrorActionPreference = 'Stop'

Write-Host "========================================================" -ForegroundColor Cyan
Write-Host "  正在打包 灵巧手独立免安装上位机 外发压缩包..." -ForegroundColor Cyan
Write-Host "========================================================" -ForegroundColor Cyan

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not $scriptDir) { $scriptDir = Get-Location }

$publishDir = Join-Path $scriptDir "publish"
$zipPath = Join-Path $scriptDir "灵巧手上位机_免安装独立版.zip"
$stagingDir = Join-Path $env:TEMP ("HandHostApp_" + [guid]::NewGuid().ToString("N"))
$targetDir = Join-Path $stagingDir "灵巧手上位机"

New-Item -ItemType Directory -Path $targetDir -Force | Out-Null

# 拷贝可执行程序、3D模型资源与核心配置文件
Copy-Item (Join-Path $publishDir "HandHostApp.exe") $targetDir -Force
Copy-Item (Join-Path $publishDir "Assets") $targetDir -Recurse -Force
Get-ChildItem -Path $publishDir -Filter "*.json" | ForEach-Object {
    Copy-Item $_.FullName $targetDir -Force
}

if (Test-Path $zipPath) {
    Remove-Item $zipPath -Force
}

Write-Host "正在生成标准 ZIP 压缩包..." -ForegroundColor Yellow
tar.exe -a -c -f $zipPath -C $stagingDir "灵巧手上位机"

# 清理临时暂存区
Remove-Item $stagingDir -Recurse -Force

$zipItem = Get-Item $zipPath
$sizeMB = [math]::Round($zipItem.Length / 1MB, 1)

Write-Host ""
Write-Host "========================================================" -ForegroundColor Green
Write-Host "  打包完成！" -ForegroundColor Green
Write-Host "  压缩包文件: $($zipItem.Name) ($sizeMB MB)" -ForegroundColor Green
Write-Host ""
Write-Host "  【外发使用指引】:" -ForegroundColor White
Write-Host "  1. 直接把生成的『$($zipItem.Name)』通过微信/QQ/网盘发送给对方。" -ForegroundColor Gray
Write-Host "  2. 对方只需解压，双击里面的「HandHostApp.exe」即可直接运行。" -ForegroundColor Gray
Write-Host "  3. 目标机器无需安装 Python，无需安装 .NET 8 运行时，即开即用！" -ForegroundColor Gray
Write-Host "========================================================" -ForegroundColor Green

param(
    [ValidateSet('Host','Target','OffsetTarget','MigrationBaseline','TcpResources','StorageAdapter','QueryServer','IntegrationQuery','IntegrationUpload','Bootloader')][string]$Mode = 'Host',
    [switch]$RunTests,
    [switch]$UnsignedLab,
    [string]$HostCompiler = 'C:/Program Files/mingw64/bin/gcc.exe',
    [string]$ArmToolchain = 'F:/Program Files/13.2 Rel1'
)
$ErrorActionPreference = 'Stop'
if ($RunTests -and $Mode -ne 'Host') { throw 'RunTests is host-only' }
if ($UnsignedLab -and $Mode -notin @('Bootloader','IntegrationUpload')) { throw 'UnsignedLab requires Bootloader or IntegrationUpload' }
if ($Mode -eq 'IntegrationUpload' -and -not $UnsignedLab) { throw 'IntegrationUpload requires explicit -UnsignedLab; laboratory only' }
$otaRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$otaBuild = Join-Path $otaRoot ('build/ota-' + $Mode.ToLowerInvariant())
if ($UnsignedLab) { $otaBuild += '-lab' }
if ($Mode -eq 'Host') {
    & cmake -S $otaRoot -B $otaBuild -G Ninja '-DAMR_TARGET=host' "-DCMAKE_C_COMPILER=$HostCompiler"
} elseif ($Mode -eq 'Bootloader') {
    $otaLab = 'OFF'
    if ($UnsignedLab) { $otaLab = 'ON' }
    & cmake -S (Join-Path $otaRoot 'bootloader') -B $otaBuild -G Ninja `
        "-DCMAKE_TOOLCHAIN_FILE=$otaRoot/cmake/arm-none-eabi.cmake" `
        "-DAMR_TOOLCHAIN_ROOT=$ArmToolchain" "-DAMR_OTA_ALLOW_UNSIGNED_LAB=$otaLab"
} else {
    $otaProfile = 'cmake/rk-velocity-topics.cmake'
    if ($Mode -eq 'OffsetTarget') { $otaProfile = 'cmake/ota-application.cmake' }
    if ($Mode -eq 'MigrationBaseline') { $otaProfile = 'cmake/ota-migration-baseline.cmake' }
    if ($Mode -eq 'TcpResources') { $otaProfile = 'cmake/ota-tcp-resources.cmake' }
    if ($Mode -eq 'StorageAdapter') { $otaProfile = 'cmake/ota-storage-adapter.cmake' }
    if ($Mode -eq 'QueryServer') { $otaProfile = 'cmake/ota-query-server.cmake' }
    if ($Mode -eq 'IntegrationQuery') { $otaProfile = 'cmake/ota-integration-query.cmake' }
    if ($Mode -eq 'IntegrationUpload') { $otaProfile = 'cmake/ota-integration-upload.cmake' }
    $otaUploadLab = 'OFF'
    if ($Mode -eq 'IntegrationUpload' -and $UnsignedLab) { $otaUploadLab = 'ON' }
    & python (Join-Path $otaRoot 'tools/prepare_ota_workspace.py') --verify-only
    if ($LASTEXITCODE -ne 0) { throw 'Pinned SDK verification failed' }
    & cmake -S $otaRoot -B $otaBuild -G Ninja `
        -C (Join-Path $otaRoot $otaProfile) `
        '-DAMR_TARGET=target' `
        "-DCMAKE_TOOLCHAIN_FILE=$otaRoot/cmake/arm-none-eabi.cmake" `
        "-DAMR_TOOLCHAIN_ROOT=$ArmToolchain" "-DAMR_OTA_ALLOW_UNSIGNED_UPLOAD_LAB=$otaUploadLab"
}
if ($LASTEXITCODE -ne 0) { throw 'Configuration failed' }
& cmake --build $otaBuild -j 6
if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
if ($Mode -ne 'Host') {
    $otaKind = 'normal'
    $otaElf = 'amr_firmware.elf'
    if ($Mode -eq 'OffsetTarget') { $otaKind = 'offset' }
    if ($Mode -eq 'MigrationBaseline') { $otaKind = 'migration' }
    if ($Mode -eq 'TcpResources') { $otaKind = 'migration' }
    if ($Mode -eq 'StorageAdapter') { $otaKind = 'storage' }
    if ($Mode -eq 'QueryServer') { $otaKind = 'storage' }
    if ($Mode -eq 'IntegrationQuery') { $otaKind = 'integration' }
    if ($Mode -eq 'IntegrationUpload') { $otaKind = 'upload' }
    if ($Mode -eq 'Bootloader') { $otaKind = 'bootloader'; $otaElf = 'amr_bootloader.elf' }
    & python (Join-Path $otaRoot 'tools/check_ota_layout.py') `
        (Join-Path $otaBuild $otaElf) --kind $otaKind `
        --objdump (Join-Path $ArmToolchain 'bin/arm-none-eabi-objdump.exe')
    if ($LASTEXITCODE -ne 0) { throw 'ELF startup/layout check failed' }
}
if ($RunTests) {
    if ($Mode -ne 'Host') { throw 'RunTests is host-only; target motion is never started' }
    & ctest --test-dir $otaBuild --output-on-failure
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed; see CTest output' }
}

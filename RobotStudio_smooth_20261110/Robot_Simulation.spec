# -*- mode: python ; coding: utf-8 -*-

# Bỏ các thư viện phần mềm không dùng để bản đóng gói nhẹ hơn (chạy: python tools/build_release.py)
# PyQt5: chỉ dùng QtCore / QtGui / QtWidgets / QtSerialPort -> bỏ QML, Quick, Web, Designer...
QT_EXCLUDES = ['PyQt5.' + m for m in (
    'QtQml', 'QtQuick', 'QtQuick3D', 'QtQuickWidgets', 'QtWebEngine', 'QtWebEngineCore', 'QtWebEngineWidgets',
    'QtWebChannel', 'QtWebSockets', 'QtWebKit', 'QtWebKitWidgets', 'QtDesigner', 'QtHelp', 'QtBluetooth',
    'QtLocation', 'QtPositioning', 'QtMultimedia', 'QtMultimediaWidgets', 'QtNfc', 'QtSensors', 'QtTest',
    'QtSql', 'QtXmlPatterns', 'QtRemoteObjects', 'QtTextToSpeech', 'QtNetworkAuth', 'QtDBus', 'QtSvg',
    'QtPrintSupport', 'QtXml', 'QtAxContainer', 'QtWinExtras', 'QtOpenGL', 'QtNetwork')]
# VTK: chỉ hiển thị lưới STL -> bỏ các nhóm đọc định dạng khoa học, VR/XR, tăng tốc VTK-m, web, kiểm thử...
VTK_EXCLUDES = ['vtkmodules.' + m for m in (
    'vtkAcceleratorsVTKmCore', 'vtkAcceleratorsVTKmDataModel', 'vtkAcceleratorsVTKmFilters',
    'vtkDomainsChemistry', 'vtkDomainsChemistryOpenGL2', 'vtkGeovisCore', 'vtkInfovisCore', 'vtkInfovisLayout',
    'vtkViewsInfovis', 'vtkWebCore', 'vtkWebGLExporter', 'vtkTestingRendering', 'vtkTestingSerialization',
    'vtkSerializationManager', 'vtkRenderingOpenXR', 'vtkRenderingOpenXRRemoting', 'vtkRenderingVR',
    'vtkRenderingVRModels', 'vtkRenderingWebXR', 'vtkRenderingVtkJS', 'vtkRenderingParallel',
    'vtkRenderingVolumeAMR', 'vtkFiltersParallel', 'vtkFiltersParallelDIY2', 'vtkFiltersParallelImaging',
    'vtkFiltersParallelStatistics', 'vtkFiltersAMR', 'vtkIOAMR', 'vtkIOAsynchronous', 'vtkIOAvmesh',
    'vtkIOCGNSReader', 'vtkIOCONVERGECFD', 'vtkIOCesium3DTiles', 'vtkIOChemistry', 'vtkIOCityGML', 'vtkIOERF',
    'vtkIOEnSight', 'vtkIOEngys', 'vtkIOExodus', 'vtkIOFDS', 'vtkIOFLUENTCFF', 'vtkIOGeoJSON', 'vtkIOH5Rage',
    'vtkIOH5part', 'vtkIOHDF', 'vtkIOIOSS', 'vtkIOInfovis', 'vtkIOLANLX3D', 'vtkIOLSDyna', 'vtkIOMINC',
    'vtkIOMotionFX', 'vtkIOMovie', 'vtkIONetCDF', 'vtkIOOMF', 'vtkIOOggTheora', 'vtkIOPIO', 'vtkIOParallel',
    'vtkIOParallelExodus', 'vtkIOParallelLSDyna', 'vtkIOParallelXML', 'vtkIOSQL', 'vtkIOSegY', 'vtkIOTRUCHAS',
    'vtkIOTecplotTable', 'vtkIOVPIC', 'vtkIOVeraOut', 'vtkIOVideo', 'vtkIOXdmf2', 'test', 'tk', 'gtk')]


a = Analysis(
    ['robot_studio.py'],
    pathex=[],
    binaries=[],
    datas=[
        ('assets/STL', 'assets/STL'),        # Mô hình 3D các khâu
        ('assets/lang', 'assets/lang'),      # File ngôn ngữ (vi.json, en.json...)
        ('assets/themes', 'assets/themes'),  # Stylesheet mẫu + bảng màu theme
        ('assets/logo.ico', 'assets'),
        ('config', 'config'),                # robot_config.xml, dh_table.xml, motor_config.json (sửa được trong dist/.../_internal/config)
    ],
    # Kết nối robot thật (import bên trong hàm): cổng COM của Qt, driver RobStride + pyserial
    hiddenimports=['PyQt5.QtSerialPort', 'hardware.robstride_driver_v0', 'hardware.motor_config', 'serial',
                   'scipy.spatial'],   # KD-tree cho kiểm tra va chạm (import bên trong hàm)
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=['tkinter', '_tkinter', 'IPython', 'jupyter', 'notebook', 'pytest'] + QT_EXCLUDES + VTK_EXCLUDES,
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name='Robot_Simulation',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon='assets/logo.ico'
)
coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    upx_exclude=[],
    name='Robot_Simulation',
)

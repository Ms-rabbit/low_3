using System;
using System.Collections.Generic;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;
using HandHostApp.Utils;

namespace HandHostApp.Controls;

public partial class HandVisualControl : UserControl
{
    // 受力状态色阶
    private static readonly Color ColorGreen  = Color.FromRgb(0x10, 0xB9, 0x81); // 空载/常态
    private static readonly Color ColorBlue   = Color.FromRgb(0x3B, 0x82, 0xF6); // 微力触碰
    private static readonly Color ColorYellow = Color.FromRgb(0xF5, 0x9E, 0x0B); // 中度负载
    private static readonly Color ColorRed    = Color.FromRgb(0xEF, 0x44, 0x44); // 极限受力

    private static readonly SolidColorBrush GreenBrush  = new(ColorGreen);
    private static readonly SolidColorBrush BlueBrush   = new(ColorBlue);
    private static readonly SolidColorBrush YellowBrush = new(ColorYellow);
    private static readonly SolidColorBrush RedBrush    = new(ColorRed);

    public bool IsRawMode { get; set; } = false;

    // 存储所有 link 的 3D 节点及每个 joint 的旋转变换对象
    private readonly Dictionary<string, Model3DGroup> _linkGroups = new();
    private readonly Dictionary<string, AxisAngleRotation3D> _jointRotations = new();

    // 指尖 3D 受力动态变色材质
    private readonly DiffuseMaterial _tipF1Material = new(new SolidColorBrush(ColorGreen)); // 右指 (F1)
    private readonly DiffuseMaterial _tipF2Material = new(new SolidColorBrush(ColorGreen)); // 左指 (F2)
    private readonly DiffuseMaterial _tipF3Material = new(new SolidColorBrush(ColorGreen)); // 中指 (F3)

    private bool _is3DInitialized = false;

    // 笛卡尔 3D 可视化叠加状态 (仅在笛卡尔监控页开启)
    private bool _showCartesianMarkers = false;
    private bool _showWorkspaceSurface = false;
    private bool _showBaseAxes = false;
    private bool _showErrorLines = true;
    private bool _showReferenceGrid = false;
    private bool _showTipAxes = false;
    private bool _showJointAxes = false;
    private bool _showJacobianVectors = false;
    private bool _isBaseTransparent = false;
    private bool _enableViewportToolbar = false;
    private bool _isPopoutMode = false;
    private bool _isReadoutCollapsed = false;

    public event EventHandler? PopoutRequested;

    // 基座与侧摆支架材质引用 (支持 X-Ray 半透明切换)
    private DiffuseMaterial? _matBase;
    private DiffuseMaterial? _matSteer;

    // 关节局部坐标系 {Joint} 缓存节点 (挂载在 _linkGroups 对应节点下自动随 URDF 转动)
    private readonly Dictionary<string, Model3DGroup> _jointAxesNodes = new();
    private static readonly string[] JointAxesTargets = { "right link", "left link1", "R.rod2", "L. rod2", "mid link" };

    // 指尖末端坐标系 {Tip} (0:F1右指, 1:F2左指, 2:F3中指)
    private readonly AxisAngleRotation3D[] _tipAxesRotX = new AxisAngleRotation3D[3];
    private readonly AxisAngleRotation3D[] _tipAxesRotZ = new AxisAngleRotation3D[3];
    private readonly TranslateTransform3D[] _tipAxesOffset = new TranslateTransform3D[3];
    private bool _tipAxesBuilt = false;

    // 最近一次姿态缓存 (用于开关切换时立即刷新指尖系与雅可比)
    private double[] _lastAngles = { 0, 0, 0, 0, 0 };

    // 每个手指 3 颗对比小球 (0:F1右指, 1:F2左指, 2:F3中指)
    private readonly TranslateTransform3D[] _targetSphereOffsets = new TranslateTransform3D[3];
    private readonly TranslateTransform3D[] _solvedSphereOffsets = new TranslateTransform3D[3];
    private readonly TranslateTransform3D[] _actualSphereOffsets = new TranslateTransform3D[3];
    private readonly ScaleTransform3D[] _fingerMarkerScales = new ScaleTransform3D[3];
    private bool _markersBuilt = false;

    private double _wsBendMin = -100.0, _wsBendMax = 30.0, _wsWaveMin = -5.0, _wsWaveMax = 90.0;
    private FingerKinematics.Cartesian3D[]? _lastTargets;
    private FingerKinematics.Cartesian3D[]? _lastSolved;
    private FingerKinematics.Cartesian3D[]? _lastActual;
    private bool[]? _lastEnabled;

    public bool ShowCartesianMarkers
    {
        get => _showCartesianMarkers;
        set
        {
            _showCartesianMarkers = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowWorkspaceSurface
    {
        get => _showWorkspaceSurface;
        set
        {
            _showWorkspaceSurface = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowBaseAxes
    {
        get => _showBaseAxes;
        set
        {
            _showBaseAxes = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowErrorLines
    {
        get => _showErrorLines;
        set
        {
            if (_showErrorLines == value) return;
            _showErrorLines = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowReferenceGrid
    {
        get => _showReferenceGrid;
        set
        {
            if (_showReferenceGrid == value) return;
            _showReferenceGrid = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowTipAxes
    {
        get => _showTipAxes;
        set
        {
            if (_showTipAxes == value) return;
            _showTipAxes = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowJointAxes
    {
        get => _showJointAxes;
        set
        {
            if (_showJointAxes == value) return;
            _showJointAxes = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool ShowJacobianVectors
    {
        get => _showJacobianVectors;
        set
        {
            if (_showJacobianVectors == value) return;
            _showJacobianVectors = value;
            RefreshCartesianOverlayVisibility();
        }
    }

    public bool IsBaseTransparent
    {
        get => _isBaseTransparent;
        set
        {
            if (_isBaseTransparent == value) return;
            _isBaseTransparent = value;
            ApplyBaseTransparency();
        }
    }

    public bool EnableViewportToolbar
    {
        get => _enableViewportToolbar;
        set
        {
            _enableViewportToolbar = value;
            ApplyLayoutMode();
        }
    }

    public bool IsPopoutMode
    {
        get => _isPopoutMode;
        set
        {
            _isPopoutMode = value;
            ApplyLayoutMode();
        }
    }

    public bool IsReadoutCollapsed
    {
        get => _isReadoutCollapsed;
        set
        {
            _isReadoutCollapsed = value;
            ApplyLayoutMode();
        }
    }

    // 严格从 3f-URDF_fixed.urdf 导出的 11 组核心活动指骨装配拓扑结构 (子节点, 父节点, STL零件, 偏移xyz, 旋转轴axis)
    // 过滤掉内部 27 根微型从动闭环推拉杆，保证主骨架在无多体物理约束求解器下 100% 紧密刚性连结、不产生浮动和破面
    private static readonly (string child, string parent, string mesh, double x, double y, double z, double ax, double ay, double az)[] UrdfJointDefs =
    {
        // 1. 左指链 (Left Finger, J5 侧摆 + J2 弯曲)
        ("left link1",  "base_link",  "left link1.STL",   0.0337,     0.014581,  0.0125,    0.0, 0.0, 1.0),
        ("L. rod2",     "left link1", "L. rod2.STL",      0.0003,     0.0155,    0.1075,    1.0, 0.0, 0.0),
        ("L.mid rod3",  "L. rod2",    "L.mid rod3.STL",  -0.01,      -0.034649,  0.040888,  1.0, 0.0, 0.0),
        ("L.tip rod4",  "L.mid rod3", "L.tip rod4.STL",   0.0004,    -0.018991,  0.022449,  1.0, 0.0, 0.0),

        // 2. 中指链 (Middle Finger, J3 弯曲，对置指)
        ("mid link",    "base_link",  "mid link.STL",    -0.0003,    -0.058919,  0.11986,   1.0, 0.0, 0.0),
        ("m.mid rod2",  "mid link",   "m.mid rod2.STL",   0.01,       0.033879,  0.040758,  1.0, 0.0, 0.0),
        ("m.tip rod3",  "m.mid rod2", "m.tip rod3.STL",  -0.0004,     0.019433,  0.022855,  1.0, 0.0, 0.0),

        // 3. 右指链 (Right Finger, J4 侧摆 + J1 弯曲)
        ("right link",  "base_link",  "right link.STL",  -0.03462,    0.014862,  0.0125,    0.0, 0.0, 1.0),
        ("R.rod2",      "right link", "R.rod2.STL",       0.0012198,  0.015218,  0.10764,   1.0, 0.0, 0.0),
        ("R. mid rod3", "R.rod2",     "R. mid rod3.STL", -0.01,      -0.034068,  0.040465,  1.0, 0.0, 0.0),
        ("R.tip rod4",  "R. mid rod3","R.tip rod4.STL",   0.0004,    -0.019539,  0.022764,  1.0, 0.0, 0.0),
    };

    public HandVisualControl()
    {
        InitializeComponent();
        Loaded += OnLoaded;
    }

    private void OnLoaded(object sender, RoutedEventArgs e)
    {
        if (_is3DInitialized) return;
        _is3DInitialized = true;
        ApplyLayoutMode();
        Init3DUrdfScene();
    }

    /// <summary>
    /// 自动根据 URDF 真实拓扑结构加载组装 CAD 实体模型
    /// </summary>
    private void Init3DUrdfScene()
    {
        try
        {
            // 启用鼠标左键拖动 360° 旋转、右键旋转、中键平移、滚轮缩放
            ViewportHand.RotateGesture = new MouseGesture(MouseAction.LeftClick);
            ViewportHand.RotateGesture2 = new MouseGesture(MouseAction.RightClick);
            ViewportHand.PanGesture = new MouseGesture(MouseAction.MiddleClick);
            ViewportHand.PanGesture2 = new MouseGesture(MouseAction.RightClick, ModifierKeys.Shift);
            ViewportHand.IsRotationEnabled = true;
            ViewportHand.IsPanEnabled = true;
            ViewportHand.IsZoomEnabled = true;
            ViewportHand.CameraMode = CameraMode.Inspect;
            ViewportHand.CameraRotationMode = CameraRotationMode.Turntable;

            // 精确设置相机视角: 3/4 俯视黄金观察视角，居中俯视抓握开距与三指对置分布
            ViewportHand.Camera = new PerspectiveCamera
            {
                Position = new Point3D(0.20, -0.32, 0.22),
                LookDirection = new Vector3D(-0.20, 0.31, -0.11),
                UpDirection = new Vector3D(0, 0, 1),
                FieldOfView = 38
            };

            string meshDir = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Assets", "Meshes");
            if (!Directory.Exists(meshDir))
            {
                string devDir = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "Assets", "Meshes");
                if (Directory.Exists(devDir)) meshDir = Path.GetFullPath(devDir);
            }
            if (!Directory.Exists(meshDir)) return;

            // 区分各零件的高质感工程材质
            _matBase = new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0x33, 0x41, 0x55))); // 手掌基座: 工业深灰
            var matBase = _matBase;
            _matSteer = new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0x47, 0x55, 0x69))); // 偏航电机支架: 哑光深钢
            var matSteer = _matSteer;
            var matBone  = new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0x25, 0x63, 0xEB))); // 指骨主干: 科技蓝

            // 1. 初始化手掌基座根节点
            var baseGroup = new Model3DGroup();
            var baseModel = LoadStl(Path.Combine(meshDir, "base_link.STL"), matBase);
            if (baseModel != null) baseGroup.Children.Add(baseModel);
            _linkGroups["base_link"] = baseGroup;

            // 2. 依次按 URDF 拓扑构建所有 11 个核心活动关节节点
            foreach (var jnt in UrdfJointDefs)
            {
                var childGroup = new Model3DGroup();

                // 旋转轴控制器
                var rot = new AxisAngleRotation3D(new Vector3D(jnt.ax, jnt.ay, jnt.az), 0);
                _jointRotations[jnt.child] = rot;

                // 关节变换组: 先绕局部轴自转 -> 再平移到父零件销轴孔位
                var tg = new Transform3DGroup();
                tg.Children.Add(new RotateTransform3D(rot));
                tg.Children.Add(new TranslateTransform3D(jnt.x, jnt.y, jnt.z));
                childGroup.Transform = tg;

                // 选择零件材质 (指尖绑定受力材质，主干绑定科技蓝，电机架绑定深钢灰)
                Material curMat;
                if (jnt.child == "R.tip rod4")      curMat = _tipF1Material;
                else if (jnt.child == "L.tip rod4") curMat = _tipF2Material;
                else if (jnt.child == "m.tip rod3") curMat = _tipF3Material;
                else if (jnt.child == "left link1" || jnt.child == "right link") curMat = matSteer;
                else curMat = matBone;

                var meshModel = LoadStl(Path.Combine(meshDir, jnt.mesh), curMat);
                if (meshModel != null) childGroup.Children.Add(meshModel);

                _linkGroups[jnt.child] = childGroup;

                // 挂载到父节点
                if (_linkGroups.TryGetValue(jnt.parent, out var parentGroup))
                {
                    parentGroup.Children.Add(childGroup);
                }
            }

            // 3. 将组装完整的机器人手放入视窗容器
            HandModelGroup.Children.Clear();
            HandModelGroup.Children.Add(_linkGroups["base_link"]);

            // 刷新初始姿态为 0° 平直自然位
            UpdatePosture(new double[] { 0, 0, 0, 0, 0 }, null, null);

            // 初始化笛卡尔 3D 叠加层 (坐标系 / 可达工作空间 / 对比小球)
            ApplyBaseTransparency();
            RefreshCartesianOverlayVisibility();
        }
        catch (Exception ex)
        {
            System.Diagnostics.Debug.WriteLine($"[3D Viewport] URDF 场景初始化异常: {ex.Message}");
        }
    }

    private static Model3DGroup? LoadStl(string filePath, Material material)
    {
        if (!File.Exists(filePath)) return null;
        try
        {
            // 每次必须全新实例化 StLReader，严禁跨文件复用（复用会导致内部缓存叠加，产生模型多重堆叠）
            var reader = new StLReader();
            var model = reader.Read(filePath);
            ApplyMaterial(model, material);
            return model;
        }
        catch
        {
            return null;
        }
    }

    private static void ApplyMaterial(Model3D model, Material material)
    {
        if (model is GeometryModel3D geom)
        {
            geom.Material = material;
            geom.BackMaterial = material;
        }
        else if (model is Model3DGroup grp)
        {
            foreach (var child in grp.Children)
            {
                ApplyMaterial(child, material);
            }
        }
    }

    /// <summary>
    /// 实时姿态与触觉更新 (40Hz 严密驱动真实 CAD 3D 骨架)
    /// </summary>
    public void UpdatePosture(double[]? angles, short[]? strain1, short[]? strain2, bool[]? isContacted = null, double[]? forcesN = null, int[]? baselines = null)
    {
        if (angles == null || angles.Length < 5) return;

        double j1 = angles[0]; // 右指弯曲
        double j2 = angles[1]; // 左指弯曲
        double j3 = angles[2]; // 中指弯曲
        double j4 = angles[3]; // 右指侧摆
        double j5 = angles[4]; // 左指侧摆

        // 1. 闭环连杆自然阶段映射解算 (电机 0° 对齐标零姿态 CAD 控制台 110° 平直挺立)
        var solR = FingerKinematics.SolveBendKinematics(j1, isMidFinger: false);
        var solL = FingerKinematics.SolveBendKinematics(j2, isMidFinger: false);
        var solM = FingerKinematics.SolveBendKinematics(j3, isMidFinger: true);

        // 2. 驱动 3D 关节骨架旋转 (与 URDF 拓扑及旋转轴 100% 对齐)
        // 右指 F1 (J4 侧摆向右外展, J1 弯曲向掌心收拢)
        if (_jointRotations.TryGetValue("right link", out var rotRWave)) rotRWave.Angle = j4;
        if (_jointRotations.TryGetValue("R.rod2", out var rotRProx))      rotRProx.Angle = solR.ProxDeg;
        if (_jointRotations.TryGetValue("R. mid rod3", out var rotRMid)) rotRMid.Angle = solR.MidDeg;
        if (_jointRotations.TryGetValue("R.tip rod4", out var rotRTip))  rotRTip.Angle = solR.TipDeg;

        // 左指 F2 (J5 侧摆向左外展, J2 弯曲向掌心收拢)
        if (_jointRotations.TryGetValue("left link1", out var rotLWave)) rotLWave.Angle = -j5;
        if (_jointRotations.TryGetValue("L. rod2", out var rotLProx))     rotLProx.Angle = solL.ProxDeg;
        if (_jointRotations.TryGetValue("L.mid rod3", out var rotLMid))   rotLMid.Angle = solL.MidDeg;
        if (_jointRotations.TryGetValue("L.tip rod4", out var rotLTip))   rotLTip.Angle = solL.TipDeg;

        // 中指 F3 (J3 弯曲向掌心收拢，对置指位于 Y<0 侧，旋转方向已在 SolveBendKinematics 中严格对齐)
        if (_jointRotations.TryGetValue("mid link", out var rotMProx))   rotMProx.Angle = solM.ProxDeg;
        if (_jointRotations.TryGetValue("m.mid rod2", out var rotMMid)) rotMMid.Angle = solM.MidDeg;
        if (_jointRotations.TryGetValue("m.tip rod3", out var rotMTip)) rotMTip.Angle = solM.TipDeg;

        // 3. 更新界面文字标签
        TxtF1Angle.Text = $"J1: {j1:F1}° | J4: {j4:F1}°";
        TxtF3Angle.Text = $"J3: {j3:F1}° (直连基座)";
        TxtF2Angle.Text = $"J2: {j2:F1}° | J5: {j5:F1}°";

        // 3.1 计算指尖笛卡尔 3D 坐标并刷新显示 (单位: mm)
        var fk1 = FingerKinematics.ComputePalmFingertipKinematics(j1, j4, FingerKinematics.FingerId.F1_Right);
        var fk2 = FingerKinematics.ComputePalmFingertipKinematics(j2, j5, FingerKinematics.FingerId.F2_Left);
        var fk3 = FingerKinematics.ComputePalmFingertipKinematics(j3, 0.0, FingerKinematics.FingerId.F3_Mid);
        TxtF1TipPos.Text = $"指尖: X:{fk1.Position.X * 1000.0:+0.0;-0.0;0.0} Y:{fk1.Position.Y * 1000.0:+0.0;-0.0;0.0} Z:{fk1.Position.Z * 1000.0:F1} mm";
        TxtF2TipPos.Text = $"指尖: X:{fk2.Position.X * 1000.0:+0.0;-0.0;0.0} Y:{fk2.Position.Y * 1000.0:+0.0;-0.0;0.0} Z:{fk2.Position.Z * 1000.0:F1} mm";
        TxtF3TipPos.Text = $"指尖: X:{fk3.Position.X * 1000.0:+0.0;-0.0;0.0} Y:{fk3.Position.Y * 1000.0:+0.0;-0.0;0.0} Z:{fk3.Position.Z * 1000.0:F1} mm";

        // 3.2 缓存当前角度并刷新指尖末端坐标系 {Tip} 与雅可比方向箭头
        _lastAngles[0] = j1; _lastAngles[1] = j2; _lastAngles[2] = j3; _lastAngles[3] = j4; _lastAngles[4] = j5;
        UpdateTipAxesAndJacobians(fk1, fk2, fk3, solR, solL, solM, j4, j5);

        // 4. 指尖触觉受力变色 (动态改变 3D 指尖 STL 材质)
        if (strain1 != null && strain1.Length >= 3 && strain2 != null && strain2.Length >= 3)
        {
            bool c1 = isContacted != null && isContacted.Length >= 3 && isContacted[0];
            bool c2 = isContacted != null && isContacted.Length >= 3 && isContacted[1];
            bool c3 = isContacted != null && isContacted.Length >= 3 && isContacted[2];

            static double CalcQuickForce(short s1, short s2) {
                double f1 = s1 < 0 ? (-0.073214 * s1) : 0.0;
                double f2 = s2 > 0 ? ( 0.067127 * s2) : 0.0;
                double maxVal = Math.Max(f1, f2);
                return Math.Max(0.0, maxVal - 0.15);
            }
            double f1 = forcesN != null && forcesN.Length >= 3 ? forcesN[0] : CalcQuickForce(strain1[0], strain2[0]);
            double f2 = forcesN != null && forcesN.Length >= 3 ? forcesN[1] : CalcQuickForce(strain1[1], strain2[1]);
            double f3 = forcesN != null && forcesN.Length >= 3 ? forcesN[2] : CalcQuickForce(strain1[2], strain2[2]);

            int b1s1 = (baselines != null && baselines.Length > 0) ? baselines[0] : 2048;
            int b1s2 = (baselines != null && baselines.Length > 1) ? baselines[1] : 2048;
            int b2s1 = (baselines != null && baselines.Length > 2) ? baselines[2] : 2048;
            int b2s2 = (baselines != null && baselines.Length > 3) ? baselines[3] : 2048;
            int b3s1 = (baselines != null && baselines.Length > 4) ? baselines[4] : 2048;
            int b3s2 = (baselines != null && baselines.Length > 5) ? baselines[5] : 2048;

            ApplyForceVisual(f1, c1, strain1[0], strain2[0], b1s1, b1s2, _tipF1Material, TxtF1Force, TxtF1StrainDetail, BadgeF1);
            ApplyForceVisual(f3, c3, strain1[2], strain2[2], b3s1, b3s2, _tipF3Material, TxtF3Force, TxtF3StrainDetail, BadgeF3);
            ApplyForceVisual(f2, c2, strain1[1], strain2[1], b2s1, b2s2, _tipF2Material, TxtF2Force, TxtF2StrainDetail, BadgeF2);
        }

        TxtSummary.Text = $"J1:{j1:F1}° | J2:{j2:F1}° | J3:{j3:F1}° | J4:{j4:F1}° | J5:{j5:F1}°";
    }

    /// <summary>
    /// 更新工作空间采样限位范围并重建 3D 可达曲面
    /// </summary>
    public void SetWorkspaceLimits(double bendMinDeg, double bendMaxDeg, double waveMinDeg, double waveMaxDeg)
    {
        if (Math.Abs(_wsBendMin - bendMinDeg) < 0.1 &&
            Math.Abs(_wsBendMax - bendMaxDeg) < 0.1 &&
            Math.Abs(_wsWaveMin - waveMinDeg) < 0.1 &&
            Math.Abs(_wsWaveMax - waveMaxDeg) < 0.1)
        {
            return;
        }
        _wsBendMin = bendMinDeg;
        _wsBendMax = bendMaxDeg;
        _wsWaveMin = waveMinDeg;
        _wsWaveMax = waveMaxDeg;

        if (_showWorkspaceSurface && _is3DInitialized)
        {
            BuildWorkspace3D();
        }
    }

    /// <summary>
    /// 更新 3D URDF 场景中的目标位置(红球)、解算位置(黄球)、实际位置(青球)及误差连线
    /// 所有坐标单位为米 (m)，严格位于手掌基座坐标系 (base_link)
    /// </summary>
    public void UpdateCartesianMarkers(
        FingerKinematics.Cartesian3D[] targets,
        FingerKinematics.Cartesian3D[] solved,
        FingerKinematics.Cartesian3D[] actual,
        bool[] enabled)
    {
        if (targets.Length < 3 || solved.Length < 3 || actual.Length < 3 || enabled.Length < 3) return;
        _lastTargets = (FingerKinematics.Cartesian3D[])targets.Clone();
        _lastSolved = (FingerKinematics.Cartesian3D[])solved.Clone();
        _lastActual = (FingerKinematics.Cartesian3D[])actual.Clone();
        _lastEnabled = (bool[])enabled.Clone();

        if (!_is3DInitialized || !_showCartesianMarkers) return;
        if (!_markersBuilt) BuildCartesianMarkerSpheres();

        var ptsTargetToSolved = new Point3DCollection();
        var ptsSolvedToActual = new Point3DCollection();

        for (int i = 0; i < 3; i++)
        {
            double s = enabled[i] ? 1.0 : 0.0;
            _fingerMarkerScales[i].ScaleX = s;
            _fingerMarkerScales[i].ScaleY = s;
            _fingerMarkerScales[i].ScaleZ = s;

            _targetSphereOffsets[i].OffsetX = targets[i].X;
            _targetSphereOffsets[i].OffsetY = targets[i].Y;
            _targetSphereOffsets[i].OffsetZ = targets[i].Z;

            _solvedSphereOffsets[i].OffsetX = solved[i].X;
            _solvedSphereOffsets[i].OffsetY = solved[i].Y;
            _solvedSphereOffsets[i].OffsetZ = solved[i].Z;

            _actualSphereOffsets[i].OffsetX = actual[i].X;
            _actualSphereOffsets[i].OffsetY = actual[i].Y;
            _actualSphereOffsets[i].OffsetZ = actual[i].Z;

            if (enabled[i] && _showErrorLines)
            {
                var pT = new Point3D(targets[i].X, targets[i].Y, targets[i].Z);
                var pS = new Point3D(solved[i].X, solved[i].Y, solved[i].Z);
                var pA = new Point3D(actual[i].X, actual[i].Y, actual[i].Z);

                if ((targets[i] - solved[i]).Length > 0.0005)
                {
                    ptsTargetToSolved.Add(pT);
                    ptsTargetToSolved.Add(pS);
                }
                if ((solved[i] - actual[i]).Length > 0.0005)
                {
                    ptsSolvedToActual.Add(pS);
                    ptsSolvedToActual.Add(pA);
                }
            }
        }

        LinesTargetToSolved.Points = ptsTargetToSolved;
        LinesSolvedToActual.Points = ptsSolvedToActual;
    }

    private void RefreshCartesianOverlayVisibility()
    {
        if (!_is3DInitialized) return;

        // 1. 基座三维坐标系 {Base} XYZ + 轴端标签 + 角落方向指示器
        if (_showBaseAxes)
        {
            if (BaseAxesGroup.Children.Count == 0) BuildBaseAxes3D();
            LabelAxisX.Text = "+X";
            LabelAxisY.Text = "+Y";
            LabelAxisZ.Text = "+Z";
            ViewportHand.ShowCoordinateSystem = true;
        }
        else
        {
            BaseAxesGroup.Children.Clear();
            LabelAxisX.Text = "";
            LabelAxisY.Text = "";
            LabelAxisZ.Text = "";
            ViewportHand.ShowCoordinateSystem = false;
        }

        // 1.1 Z=0 平面 10mm 标尺网格
        ReferenceGridVisual.Visible = _showReferenceGrid;

        // 1.2 运动学关节局部坐标系 {Joint} (直接挂在 URDF 骨骼节点下)
        RefreshJointAxesVisibility();

        // 1.3 指尖末端坐标系 {Tip} 与雅可比速度方向箭头
        if (_showTipAxes)
        {
            if (!_tipAxesBuilt) BuildTipAxes3D();
        }
        else
        {
            TipAxesGroup.Children.Clear();
            _tipAxesBuilt = false;
        }

        if (!_showJacobianVectors)
        {
            JacobianVectorsGroup.Children.Clear();
        }

        if (_showTipAxes || _showJacobianVectors)
        {
            RefreshTipOverlaysFromLastAngles();
        }

        // 2. 可达工作空间 3D 曲面/曲线
        if (_showWorkspaceSurface)
        {
            if (WorkspaceGroup.Children.Count == 0) BuildWorkspace3D();
        }
        else
        {
            WorkspaceGroup.Children.Clear();
        }

        // 3. 目标/解算/实际三球对比标注 + 误差连线
        if (_showCartesianMarkers)
        {
            if (!_markersBuilt) BuildCartesianMarkerSpheres();
            if (_lastTargets != null && _lastSolved != null && _lastActual != null && _lastEnabled != null)
            {
                UpdateCartesianMarkers(_lastTargets, _lastSolved, _lastActual, _lastEnabled);
            }
        }
        else
        {
            CartesianMarkersGroup.Children.Clear();
            _markersBuilt = false;
            LinesTargetToSolved.Points = null;
            LinesSolvedToActual.Points = null;
        }

        CartesianLegendOverlay.Visibility = (_showCartesianMarkers || _showBaseAxes || _showWorkspaceSurface || _showTipAxes || _showJointAxes)
            ? Visibility.Visible
            : Visibility.Collapsed;
    }

    private void BuildBaseAxes3D()
    {
        BaseAxesGroup.Children.Clear();
        var origin = new Point3D(0, 0, 0);

        // 原点白球
        var mbOrigin = new MeshBuilder(false, false);
        mbOrigin.AddSphere(origin, 0.0040, 16, 12);
        var matOrigin = new DiffuseMaterial(new SolidColorBrush(Colors.White));
        BaseAxesGroup.Children.Add(new GeometryModel3D(mbOrigin.ToMesh(), matOrigin));

        // +X 轴 (红, 指向左指 F2 侧, 延长至 130mm 穿透壳体)
        var mbX = new MeshBuilder(false, false);
        mbX.AddArrow(origin, new Point3D(0.130, 0, 0), 0.0026, 3.2, 14);
        var matX = CreateGlowingMaterial(Color.FromRgb(0xEF, 0x44, 0x44));
        BaseAxesGroup.Children.Add(new GeometryModel3D(mbX.ToMesh(), matX));

        // -X 负半轴辅助细线 (半透明红, 90mm)
        var mbNegX = new MeshBuilder(false, false);
        mbNegX.AddCylinder(origin, new Point3D(-0.090, 0, 0), 0.0009, 8);
        var matNegX = new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(0x70, 0xEF, 0x44, 0x44)));
        BaseAxesGroup.Children.Add(new GeometryModel3D(mbNegX.ToMesh(), matNegX));

        // +Y 轴 (绿, 指向 F1/F2 双指侧, 延长至 130mm 穿透壳体)
        var mbY = new MeshBuilder(false, false);
        mbY.AddArrow(origin, new Point3D(0, 0.130, 0), 0.0026, 3.2, 14);
        var matY = CreateGlowingMaterial(Color.FromRgb(0x22, 0xC5, 0x5E));
        BaseAxesGroup.Children.Add(new GeometryModel3D(mbY.ToMesh(), matY));

        // -Y 负半轴辅助细线 (半透明绿, 90mm)
        var mbNegY = new MeshBuilder(false, false);
        mbNegY.AddCylinder(origin, new Point3D(0, -0.090, 0), 0.0009, 8);
        var matNegY = new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(0x70, 0x22, 0xC5, 0x5E)));
        BaseAxesGroup.Children.Add(new GeometryModel3D(mbNegY.ToMesh(), matNegY));

        // +Z 轴 (蓝, 竖直向上, 延长至 230mm 超出指尖)
        var mbZ = new MeshBuilder(false, false);
        mbZ.AddArrow(origin, new Point3D(0, 0, 0.230), 0.0026, 3.2, 14);
        var matZ = CreateGlowingMaterial(Color.FromRgb(0x3B, 0x82, 0xF6));
        BaseAxesGroup.Children.Add(new GeometryModel3D(mbZ.ToMesh(), matZ));
    }

    private static Model3DGroup BuildTriadGroup(double axisLength, double diameter)
    {
        var group = new Model3DGroup();
        var origin = new Point3D(0, 0, 0);

        var mbX = new MeshBuilder(false, false);
        mbX.AddArrow(origin, new Point3D(axisLength, 0, 0), diameter, 3.0, 10);
        group.Children.Add(new GeometryModel3D(mbX.ToMesh(), CreateGlowingMaterial(Color.FromRgb(0xEF, 0x44, 0x44))));

        var mbY = new MeshBuilder(false, false);
        mbY.AddArrow(origin, new Point3D(0, axisLength, 0), diameter, 3.0, 10);
        group.Children.Add(new GeometryModel3D(mbY.ToMesh(), CreateGlowingMaterial(Color.FromRgb(0x22, 0xC5, 0x5E))));

        var mbZ = new MeshBuilder(false, false);
        mbZ.AddArrow(origin, new Point3D(0, 0, axisLength), diameter, 3.0, 10);
        group.Children.Add(new GeometryModel3D(mbZ.ToMesh(), CreateGlowingMaterial(Color.FromRgb(0x3B, 0x82, 0xF6))));

        return group;
    }

    private void RefreshJointAxesVisibility()
    {
        foreach (var linkName in JointAxesTargets)
        {
            if (!_linkGroups.TryGetValue(linkName, out var linkGroup)) continue;

            if (_showJointAxes)
            {
                if (!_jointAxesNodes.TryGetValue(linkName, out var triad))
                {
                    triad = BuildTriadGroup(axisLength: 0.026, diameter: 0.0016);
                    _jointAxesNodes[linkName] = triad;
                }
                if (!linkGroup.Children.Contains(triad))
                {
                    linkGroup.Children.Add(triad);
                }
            }
            else if (_jointAxesNodes.TryGetValue(linkName, out var triad))
            {
                linkGroup.Children.Remove(triad);
            }
        }
    }

    private void BuildTipAxes3D()
    {
        TipAxesGroup.Children.Clear();
        for (int i = 0; i < 3; i++)
        {
            var triad = BuildTriadGroup(axisLength: 0.018, diameter: 0.0013);
            _tipAxesRotX[i] = new AxisAngleRotation3D(new Vector3D(1, 0, 0), 0);
            _tipAxesRotZ[i] = new AxisAngleRotation3D(new Vector3D(0, 0, 1), 0);
            _tipAxesOffset[i] = new TranslateTransform3D();

            var tg = new Transform3DGroup();
            tg.Children.Add(new RotateTransform3D(_tipAxesRotX[i]));
            tg.Children.Add(new RotateTransform3D(_tipAxesRotZ[i]));
            tg.Children.Add(_tipAxesOffset[i]);
            triad.Transform = tg;

            TipAxesGroup.Children.Add(triad);
        }
        _tipAxesBuilt = true;
    }

    private void RefreshTipOverlaysFromLastAngles()
    {
        double j1 = _lastAngles[0], j2 = _lastAngles[1], j3 = _lastAngles[2], j4 = _lastAngles[3], j5 = _lastAngles[4];
        var solR = FingerKinematics.SolveBendKinematics(j1, isMidFinger: false);
        var solL = FingerKinematics.SolveBendKinematics(j2, isMidFinger: false);
        var solM = FingerKinematics.SolveBendKinematics(j3, isMidFinger: true);
        var fk1 = FingerKinematics.ComputePalmFingertipKinematics(j1, j4, FingerKinematics.FingerId.F1_Right);
        var fk2 = FingerKinematics.ComputePalmFingertipKinematics(j2, j5, FingerKinematics.FingerId.F2_Left);
        var fk3 = FingerKinematics.ComputePalmFingertipKinematics(j3, 0.0, FingerKinematics.FingerId.F3_Mid);
        UpdateTipAxesAndJacobians(fk1, fk2, fk3, solR, solL, solM, j4, j5);
    }

    private void UpdateTipAxesAndJacobians(
        FingerKinematics.PalmFingertipKinematics fk1,
        FingerKinematics.PalmFingertipKinematics fk2,
        FingerKinematics.PalmFingertipKinematics fk3,
        FingerKinematics.FingerJointAngles solR,
        FingerKinematics.FingerJointAngles solL,
        FingerKinematics.FingerJointAngles solM,
        double j4, double j5)
    {
        if (!_is3DInitialized) return;

        if (_showTipAxes)
        {
            if (!_tipAxesBuilt) BuildTipAxes3D();

            // F1 右指: 绕局部 X 累计弯曲 -> 绕 Z 侧摆 (+J4) -> 平移到指尖
            _tipAxesRotX[0].Angle = solR.ProxDeg + solR.MidDeg + solR.TipDeg;
            _tipAxesRotZ[0].Angle = j4;
            _tipAxesOffset[0].OffsetX = fk1.Position.X;
            _tipAxesOffset[0].OffsetY = fk1.Position.Y;
            _tipAxesOffset[0].OffsetZ = fk1.Position.Z;

            // F2 左指: 绕局部 X 累计弯曲 -> 绕 Z 侧摆 (-J5) -> 平移到指尖
            _tipAxesRotX[1].Angle = solL.ProxDeg + solL.MidDeg + solL.TipDeg;
            _tipAxesRotZ[1].Angle = -j5;
            _tipAxesOffset[1].OffsetX = fk2.Position.X;
            _tipAxesOffset[1].OffsetY = fk2.Position.Y;
            _tipAxesOffset[1].OffsetZ = fk2.Position.Z;

            // F3 中指: 绕局部 X 累计弯曲 -> 无侧摆 -> 平移到指尖
            _tipAxesRotX[2].Angle = solM.ProxDeg + solM.MidDeg + solM.TipDeg;
            _tipAxesRotZ[2].Angle = 0.0;
            _tipAxesOffset[2].OffsetX = fk3.Position.X;
            _tipAxesOffset[2].OffsetY = fk3.Position.Y;
            _tipAxesOffset[2].OffsetZ = fk3.Position.Z;
        }

        if (_showJacobianVectors)
        {
            JacobianVectorsGroup.Children.Clear();
            var matBend = CreateGlowingMaterial(Color.FromRgb(0xE8, 0x79, 0xF9)); // 弯曲雅可比: 亮洋红
            var matWave = CreateGlowingMaterial(Color.FromRgb(0xFB, 0x92, 0x3C)); // 侧摆雅可比: 亮橙色

            AddJacobianArrow(fk1.Position, fk1.JacobianBend, matBend);
            AddJacobianArrow(fk1.Position, fk1.JacobianWave, matWave);
            AddJacobianArrow(fk2.Position, fk2.JacobianBend, matBend);
            AddJacobianArrow(fk2.Position, fk2.JacobianWave, matWave);
            AddJacobianArrow(fk3.Position, fk3.JacobianBend, matBend);
        }
    }

    private void AddJacobianArrow(FingerKinematics.Cartesian3D origin, FingerKinematics.Cartesian3D jac, Material mat)
    {
        double len = jac.Length;
        if (len < 1e-6) return;
        const double arrowLen = 0.028; // 统一可视化箭头长度 28mm
        var dir = jac / len;
        var p0 = new Point3D(origin.X, origin.Y, origin.Z);
        var p1 = new Point3D(origin.X + dir.X * arrowLen, origin.Y + dir.Y * arrowLen, origin.Z + dir.Z * arrowLen);
        var mb = new MeshBuilder(false, false);
        mb.AddArrow(p0, p1, 0.0016, 3.0, 10);
        JacobianVectorsGroup.Children.Add(new GeometryModel3D(mb.ToMesh(), mat));
    }

    private void ApplyBaseTransparency()
    {
        if (_matBase?.Brush is SolidColorBrush baseBrush)
        {
            baseBrush.Color = _isBaseTransparent
                ? Color.FromArgb(0x45, 0x33, 0x41, 0x55)
                : Color.FromRgb(0x33, 0x41, 0x55);
        }
        if (_matSteer?.Brush is SolidColorBrush steerBrush)
        {
            steerBrush.Color = _isBaseTransparent
                ? Color.FromArgb(0x55, 0x47, 0x55, 0x69)
                : Color.FromRgb(0x47, 0x55, 0x69);
        }
    }

    private void ApplyLayoutMode()
    {
        if (ViewportToolbar != null)
        {
            ViewportToolbar.Visibility = _enableViewportToolbar ? Visibility.Visible : Visibility.Collapsed;
        }
        if (TxtTopLeftHint != null)
        {
            TxtTopLeftHint.Text = _enableViewportToolbar
                ? "左键旋转 · 滚轮缩放"
                : "🖐️ 3D CAD 实体模型 · 鼠标左键旋转 滚轮缩放";
        }
        if (HeaderSection != null)
        {
            HeaderSection.Visibility = _isPopoutMode ? Visibility.Collapsed : Visibility.Visible;
        }
        if (StatusFooterSection != null)
        {
            StatusFooterSection.Visibility = _isPopoutMode ? Visibility.Collapsed : Visibility.Visible;
        }
        if (BtnPopout3D != null)
        {
            BtnPopout3D.Visibility = _isPopoutMode ? Visibility.Collapsed : Visibility.Visible;
        }
        if (BtnToggleReadout != null)
        {
            BtnToggleReadout.Visibility = _isPopoutMode ? Visibility.Collapsed : Visibility.Visible;
            BtnToggleReadout.Content = _isReadoutCollapsed ? "展开读数" : "收起读数";
        }
        if (ReadoutCardSection != null)
        {
            ReadoutCardSection.Visibility = (_isPopoutMode || _isReadoutCollapsed) ? Visibility.Collapsed : Visibility.Visible;
        }
    }

    // =========================================================================
    // 3D 视窗快捷缩放、标准三视图切换与独立弹窗事件
    // =========================================================================

    private static readonly Point3D DefaultFocusTarget = new(0.0, -0.01, 0.11);

    private void ScaleCameraDistance(double factor)
    {
        if (ViewportHand.Camera is not PerspectiveCamera cam) return;
        Vector3D offset = cam.Position - DefaultFocusTarget;
        double dist = offset.Length;
        double newDist = Math.Clamp(dist * factor, 0.09, 1.20);
        if (dist > 1e-6)
        {
            offset.Normalize();
            cam.Position = DefaultFocusTarget + offset * newDist;
            cam.LookDirection = DefaultFocusTarget - cam.Position;
        }
    }

    private void SetCameraPreset(Point3D pos, Vector3D up)
    {
        if (ViewportHand.Camera is not PerspectiveCamera cam) return;
        cam.Position = pos;
        cam.LookDirection = DefaultFocusTarget - pos;
        cam.UpDirection = up;
    }

    private void OnZoomInClick(object sender, RoutedEventArgs e) => ScaleCameraDistance(0.82);
    private void OnZoomOutClick(object sender, RoutedEventArgs e) => ScaleCameraDistance(1.22);

    private void OnResetCameraClick(object sender, RoutedEventArgs e)
    {
        if (ViewportHand.Camera is not PerspectiveCamera cam) return;
        cam.Position = new Point3D(0.20, -0.32, 0.22);
        cam.LookDirection = new Vector3D(-0.20, 0.31, -0.11);
        cam.UpDirection = new Vector3D(0, 0, 1);
    }

    private void OnViewFrontClick(object sender, RoutedEventArgs e) => SetCameraPreset(new Point3D(0.0, -0.38, 0.11), new Vector3D(0, 0, 1));
    private void OnViewSideClick(object sender, RoutedEventArgs e)  => SetCameraPreset(new Point3D(0.38, -0.01, 0.11), new Vector3D(0, 0, 1));
    private void OnViewTopClick(object sender, RoutedEventArgs e)   => SetCameraPreset(new Point3D(0.0, -0.01, 0.48), new Vector3D(0, 1, 0));

    private void OnToggleReadoutClick(object sender, RoutedEventArgs e)
    {
        IsReadoutCollapsed = !IsReadoutCollapsed;
    }

    private void OnPopoutClick(object sender, RoutedEventArgs e)
    {
        PopoutRequested?.Invoke(this, EventArgs.Empty);
    }

    private void BuildWorkspace3D()
    {
        WorkspaceGroup.Children.Clear();

        // 1. F1 右指可达 2D 曲面 (半透明翡翠绿)
        AddSurfaceWorkspaceMesh(
            FingerKinematics.FingerId.F1_Right,
            Color.FromArgb(0x4A, 0x10, 0xB9, 0x81));

        // 2. F2 左指可达 2D 曲面 (半透明天蓝)
        AddSurfaceWorkspaceMesh(
            FingerKinematics.FingerId.F2_Left,
            Color.FromArgb(0x4A, 0x3B, 0x82, 0xF6));

        // 3. F3 中指可达 1D 空间弧线 (半透明琥珀橙管状轨迹)
        var ws3 = FingerKinematics.ComputeFingerWorkspace(
            FingerKinematics.FingerId.F3_Mid, _wsBendMin, _wsBendMax, 0.0, 0.0, bendSteps: 36, waveSteps: 1);
        var path3 = new List<Point3D>(ws3.BendSteps);
        for (int ib = 0; ib < ws3.BendSteps; ib++)
        {
            var p = ws3.SamplePoints[ib, 0];
            path3.Add(new Point3D(p.X, p.Y, p.Z));
        }
        var mb3 = new MeshBuilder(false, false);
        mb3.AddTube(path3, 0.0026, 10, false);
        var mat3 = new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(0xB8, 0xF5, 0x9E, 0x0B)));
        var gm3 = new GeometryModel3D(mb3.ToMesh(), mat3) { BackMaterial = mat3 };
        WorkspaceGroup.Children.Add(gm3);
    }

    private void AddSurfaceWorkspaceMesh(FingerKinematics.FingerId finger, Color surfaceColor)
    {
        var ws = FingerKinematics.ComputeFingerWorkspace(
            finger, _wsBendMin, _wsBendMax, _wsWaveMin, _wsWaveMax, bendSteps: 22, waveSteps: 16);

        var mb = new MeshBuilder(false, false);
        for (int ib = 0; ib < ws.BendSteps - 1; ib++)
        {
            for (int iw = 0; iw < ws.WaveSteps - 1; iw++)
            {
                var p00 = ws.SamplePoints[ib, iw];
                var p10 = ws.SamplePoints[ib + 1, iw];
                var p11 = ws.SamplePoints[ib + 1, iw + 1];
                var p01 = ws.SamplePoints[ib, iw + 1];

                mb.AddQuad(
                    new Point3D(p00.X, p00.Y, p00.Z),
                    new Point3D(p10.X, p10.Y, p10.Z),
                    new Point3D(p11.X, p11.Y, p11.Z),
                    new Point3D(p01.X, p01.Y, p01.Z));
            }
        }

        var mat = new DiffuseMaterial(new SolidColorBrush(surfaceColor));
        var gm = new GeometryModel3D(mb.ToMesh(), mat) { BackMaterial = mat };
        WorkspaceGroup.Children.Add(gm);
    }

    private void BuildCartesianMarkerSpheres()
    {
        CartesianMarkersGroup.Children.Clear();

        var targetMesh = CreateSphereMesh(0.0040); // 目标红球 (r=4.0mm)
        var solvedMesh = CreateSphereMesh(0.0033); // 解算黄球 (r=3.3mm)
        var actualMesh = CreateSphereMesh(0.0028); // 实际青球 (r=2.8mm)

        var matTarget = CreateGlowingMaterial(Color.FromRgb(0xEF, 0x44, 0x44));
        var matSolved = CreateGlowingMaterial(Color.FromRgb(0xFA, 0xCC, 0x15));
        var matActual = CreateGlowingMaterial(Color.FromRgb(0x06, 0xB6, 0xD4));

        for (int i = 0; i < 3; i++)
        {
            var scale = new ScaleTransform3D(1, 1, 1);
            _fingerMarkerScales[i] = scale;

            _targetSphereOffsets[i] = new TranslateTransform3D();
            _solvedSphereOffsets[i] = new TranslateTransform3D();
            _actualSphereOffsets[i] = new TranslateTransform3D();

            CartesianMarkersGroup.Children.Add(CreateMarkerModel(targetMesh, matTarget, scale, _targetSphereOffsets[i]));
            CartesianMarkersGroup.Children.Add(CreateMarkerModel(solvedMesh, matSolved, scale, _solvedSphereOffsets[i]));
            CartesianMarkersGroup.Children.Add(CreateMarkerModel(actualMesh, matActual, scale, _actualSphereOffsets[i]));
        }

        _markersBuilt = true;
    }

    private static MeshGeometry3D CreateSphereMesh(double radius)
    {
        var mb = new MeshBuilder(false, false);
        mb.AddSphere(new Point3D(0, 0, 0), radius, 18, 12);
        var mesh = mb.ToMesh();
        mesh.Freeze();
        return mesh;
    }

    private static Material CreateGlowingMaterial(Color c)
    {
        var mg = new MaterialGroup();
        mg.Children.Add(new DiffuseMaterial(new SolidColorBrush(c)));
        mg.Children.Add(new EmissiveMaterial(new SolidColorBrush(Color.FromArgb(0x70, c.R, c.G, c.B))));
        return mg;
    }

    private static GeometryModel3D CreateMarkerModel(MeshGeometry3D mesh, Material mat, ScaleTransform3D scale, TranslateTransform3D offset)
    {
        var tg = new Transform3DGroup();
        tg.Children.Add(scale);
        tg.Children.Add(offset);
        return new GeometryModel3D(mesh, mat)
        {
            BackMaterial = mat,
            Transform = tg
        };
    }

    private void ApplyForceVisual(double forceN, bool isContact, short s1, short s2, int base1, int base2,
        DiffuseMaterial tipMaterial, TextBlock txtForce, TextBlock txtDetail, TextBlock badge)
    {
        txtForce.Text = $"接触力: {forceN:F2} N";
        if (IsRawMode)
        {
            txtDetail.Text = $"S1: {base1 + s1} ADC | S2: {base2 + s2} ADC";
        }
        else
        {
            txtDetail.Text = $"S1: {s1} cts | S2: {s2} cts";
        }

        Color targetColor;
        SolidColorBrush targetBrush;
        string badgeText;

        if (forceN >= 3.0)
        {
            targetColor = ColorRed;
            targetBrush = RedBrush;
            badgeText = "强力";
        }
        else if (forceN >= 0.5)
        {
            targetColor = ColorYellow;
            targetBrush = YellowBrush;
            badgeText = "适度";
        }
        else if (isContact || forceN >= 0.05)
        {
            targetColor = ColorBlue;
            targetBrush = BlueBrush;
            badgeText = "微触";
        }
        else
        {
            targetColor = ColorGreen;
            targetBrush = GreenBrush;
            badgeText = "空载";
        }

        badge.Text = badgeText;
        badge.Foreground = targetBrush;

        if (tipMaterial.Brush is SolidColorBrush scb)
        {
            scb.Color = targetColor;
        }
        else
        {
            tipMaterial.Brush = new SolidColorBrush(targetColor);
        }
    }
}

using System.Globalization;
using Unity.Entities;
using UnityEngine;
using UnityEngine.EventSystems;
using UI = UnityEngine.UI;

/// <summary>Presentation controls for the city camera. The simulation owns its fixed step.</summary>
[RequireComponent(typeof(Camera)), DisallowMultipleComponent]
public sealed partial class TrafficViewControls : MonoBehaviour
{
    [SerializeField, Min(1f)] float flightSpeed = 22f;
    [SerializeField, Min(0.1f)] float mouseSensitivity = 2.5f;
    [SerializeField, Tooltip("World X/Z offset from the map centre to the first junction in fly mode.")]
    Vector2 flyFocusOffset = new(30f, 30f);
    const float MaxSpeed = 5f;
    const int Width = 608;
    static readonly Color32 Slate = new(17, 30, 43, 255);
    static readonly Color32 Surface = new(44, 63, 80, 255);
    static readonly Color32 Rail = new(90, 115, 136, 255);
    static readonly Color32 Mint = new(111, 232, 193, 255);
    static readonly Color32 Amber = new(255, 192, 98, 255);
    static readonly Color32 Ink = new(10, 37, 42, 255);
    static readonly Color32 White = new(242, 248, 252, 255);
    static readonly Color32 Muted = new(181, 202, 218, 255);

    Camera view;
    Pose mapPose;
    bool mapOrtho, looking, oldVisibility, ownsTime;
    CursorLockMode oldLock;
    float yaw, pitch, previousTime, displayed = -1f, resumeSpeed = 1f;
    Canvas hud;
    RectTransform toolbar, hint;
    UI.Slider speed;
    UI.Slider traffic, pedestrians;
    UI.Text requested, active, waiting, walkTarget, onFoot;
    EntityQuery cars, walkers;
    RectTransform populationRow;
    Entity cityOwner;
    World cityWorld;
    float nextPopulationRead;
    int lastRequested = -1, lastActive = -1, lastWaiting = -1, lastWalkTarget = -1, lastOnFoot = -1;
    UI.Text rate, pauseText, cameraText;
    Sprite rounded;
    Font font;

    public bool IsFlying { get; private set; }

    void OnEnable()
    {
        view = GetComponent<Camera>();
        if (!hud) BuildHud();
        hud.gameObject.SetActive(true);
        ShowSpeed(Time.timeScale);
        ShowMode();
    }

    void OnDisable()
    {
        CancelDecisionCapture();
        ReleasePopulation();
        nextPopulationRead = 0;
        ResetControls();
        if (hud) hud.gameObject.SetActive(false);
    }

    void OnDestroy()
    {
        if (hud) Destroy(hud.gameObject);
        if (rounded)
        {
            Destroy(rounded.texture);
            Destroy(rounded);
        }
    }

    public void ResetControls()
    {
        ReleaseMouse();
        CloseInspector();
        SetFlyMode(false);
        if (ownsTime && Time.timeScale == displayed) Time.timeScale = previousTime;
        ownsTime = false;
        ShowSpeed(Time.timeScale);
    }

    public void SetSpeed(float multiplier)
    {
        if (float.IsNaN(multiplier) || float.IsInfinity(multiplier)) return;
        if (!ownsTime || Time.timeScale != displayed) previousTime = Time.timeScale;
        ownsTime = true;
        Time.timeScale = Mathf.Round(Mathf.Clamp(multiplier, 0f, MaxSpeed) * 10f) * 0.1f;
        ShowSpeed(Time.timeScale);
    }

    public void TogglePause()
    {
        if (Time.timeScale > 0f) resumeSpeed = Time.timeScale;
        SetSpeed(Time.timeScale > 0f ? 0f : resumeSpeed);
    }

    void ShowSpeed(float value)
    {
        displayed = value;
        if (value > 0f) resumeSpeed = value;
        if (!speed) return;
        speed.SetValueWithoutNotify(value);
        rate.text = value.ToString("0.0", CultureInfo.InvariantCulture) + "x";
        rate.color = value == 0f ? Amber : Mint;
        pauseText.text = value == 0f ? "Resume" : "Pause";
    }

    public void ToggleCamera() => SetFlyMode(!IsFlying);

    public void SetFlyMode(bool fly)
    {
        if (fly == IsFlying) return;
        if (!view) view = GetComponent<Camera>();
        if (!view) return;
        if (fly)
        {
            mapPose = new Pose(transform.position, transform.rotation);
            mapOrtho = view.orthographic;
            // The demo map centres on the roofs. Start above the street looking
            // at the junction on the far corner of that same block.
            var ray = view.ViewportPointToRay(new Vector3(0.5f, 0.5f));
            var ground = new Plane(Vector3.up, Vector3.zero);
            var target = ground.Raycast(ray, out float distance) ? ray.GetPoint(distance) : transform.position;
            target += new Vector3(flyFocusOffset.x, 0f, flyFocusOffset.y);
            yaw = transform.eulerAngles.y;
            pitch = 28f;
            var rotation = Quaternion.Euler(pitch, yaw, 0);
            float offset = Mathf.Clamp(view.orthographicSize, 15f, 85f);
            transform.SetPositionAndRotation(target - rotation * Vector3.forward * offset, rotation);
            view.orthographic = false;
        }
        else
        {
            ReleaseMouse();
            transform.SetPositionAndRotation(mapPose.position, mapPose.rotation);
            view.orthographic = mapOrtho;
        }
        IsFlying = fly;
        ShowMode();
    }

    void ShowMode()
    {
        if (!cameraText) return;
        cameraText.text = IsFlying ? "Map view" : "Fly camera";
        hint.gameObject.SetActive(IsFlying);
    }

    void OnApplicationFocus(bool focused)
    {
        if (!focused) ReleaseMouse();
    }

    void ReleaseMouse()
    {
        if (!looking) return;
        looking = false;
        Cursor.lockState = oldLock;
        Cursor.visible = oldVisibility;
    }

    void Update()
    {
        if (Time.unscaledTime >= nextPopulationRead)
        {
            nextPopulationRead = Time.unscaledTime + 0.25f;
            RefreshPopulation();
        }
        if (Time.timeScale != displayed)
        {
            ownsTime = false;
            ShowSpeed(Time.timeScale);
        }
        if (!Application.isFocused) return;
        if (Input.GetKeyDown(KeyCode.F8)) CaptureTrafficDecisions();
        if (!looking && Input.GetKeyDown(KeyCode.Escape)) CloseInspector();
        if (!looking && Input.GetMouseButtonDown(0) && !Input.GetMouseButton(1) &&
            !(EventSystem.current && EventSystem.current.IsPointerOverGameObject()))
            InspectAt(Input.mousePosition);
        if (!IsFlying) return;
        if (looking && (!Input.GetMouseButton(1) || Input.GetKeyDown(KeyCode.Escape))) ReleaseMouse();
        if (Input.GetMouseButtonDown(1) && !Input.GetMouseButton(0) &&
            !OverHud(Input.mousePosition) &&
            !(EventSystem.current && EventSystem.current.IsPointerOverGameObject()))
        {
            oldLock = Cursor.lockState;
            oldVisibility = Cursor.visible;
            Cursor.lockState = CursorLockMode.Locked;
            Cursor.visible = false;
            looking = true;
        }
        var movement = new Vector3(Axis(KeyCode.D, KeyCode.A), Axis(KeyCode.E, KeyCode.Q), Axis(KeyCode.W, KeyCode.S));
        var look = looking ? new Vector2(Input.GetAxisRaw("Mouse X"), Input.GetAxisRaw("Mouse Y")) * mouseSensitivity : Vector2.zero;
        FlightStep(movement, look, Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift),
            Mathf.Min(Time.unscaledDeltaTime, 0.1f));
    }

    static int Axis(KeyCode positive, KeyCode negative) =>
        (Input.GetKey(positive) ? 1 : 0) - (Input.GetKey(negative) ? 1 : 0);

    public void FlightStep(Vector3 localMove, Vector2 lookDegrees, bool boost, float unscaledSeconds)
    {
        if (!IsFlying) return;
        if (lookDegrees != Vector2.zero)
        {
            yaw += lookDegrees.x;
            pitch = Mathf.Clamp(pitch - lookDegrees.y, -89f, 89f);
            transform.rotation = Quaternion.Euler(pitch, yaw, 0f);
        }
        if (localMove == Vector3.zero || unscaledSeconds <= 0f) return;
        var delta = Quaternion.Euler(0, yaw, 0) * Vector3.ClampMagnitude(localMove, 1f);
        var position = transform.position + delta * (flightSpeed * (boost ? 3f : 1f) * unscaledSeconds);
        position.y = Mathf.Max(1.5f, position.y);
        transform.position = position;
    }

    void BuildHud()
    {
        font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        rounded = MakeRoundedSprite();
        var root = new GameObject("TrafficHUD", typeof(RectTransform), typeof(Canvas),
            typeof(UI.CanvasScaler), typeof(UI.GraphicRaycaster));
        hud = root.GetComponent<Canvas>();
        hud.renderMode = RenderMode.ScreenSpaceOverlay;
        hud.sortingOrder = 10;
        var scaler = root.GetComponent<UI.CanvasScaler>();
        scaler.uiScaleMode = UI.CanvasScaler.ScaleMode.ScaleWithScreenSize;
        scaler.referenceResolution = new Vector2(1440, 900);
        scaler.matchWidthOrHeight = 0.5f;
        if (!FindAnyObjectByType<EventSystem>())
        {
            var events = new GameObject("TrafficEvents", typeof(EventSystem), typeof(StandaloneInputModule));
            events.transform.SetParent(root.transform, false);
        }
        var safe = Rect(root.transform, "SafeArea", 0, 0, 0, 0);
        safe.gameObject.AddComponent<UI.SafeArea>().Edges = UI.SafeArea.SafeAreaMode.Top |
            UI.SafeArea.SafeAreaMode.Right | UI.SafeArea.SafeAreaMode.Bottom | UI.SafeArea.SafeAreaMode.Left;
        toolbar = Panel(safe, "Toolbar", 20, 68);
        pauseText = Button("PauseButton", "Pause", 12, 96, false, TogglePause);
        Label(toolbar, "SpeedCaption", "SPEED", 120, 9, 72, 18, 14, Muted);
        rate = Label(toolbar, "SpeedValue", "", 120, 25, 72, 34, 24, Mint);
        BuildSlider();
        Button("NormalButton", "1x", 372, 56, false, () => SetSpeed(1f));
        Image(Rect(toolbar, "Divider", 444, 18, 1, 32), Surface, false);
        cameraText = Button("CameraButton", "Fly camera", 461, 135, true, ToggleCamera);
        hint = Panel(safe, "FlightHint", 96, 42);
        BuildPopulation();
        string accent = ColorUtility.ToHtmlStringRGB(Mint);
        Label(hint, "Keys", $"<color=#{accent}>WASD</color>  Move      <color=#{accent}>Q / E</color>  Down / up      " +
            $"<color=#{accent}>Shift</color>  Boost      <color=#{accent}>Hold RMB</color>  Look",
            8, 0, Width - 16, 42, 16, White);
    }

    void BuildSlider()
    {
        speed = Slider(toolbar, "SpeedSlider", 196, 12, 164);
        speed.minValue = 0f;
        speed.maxValue = MaxSpeed;
        for (int i = 0; i <= MaxSpeed; ++i)
        {
            var mark = Rect(speed.transform, "SpeedMark", 9 + Mathf.RoundToInt(144f * i / MaxSpeed), 34, 2, 4);
            Image(mark, i == 1 ? Mint : Muted, false);
        }
        speed.onValueChanged.AddListener(SetSpeed);
    }

    UI.Slider Slider(Transform parent, string title, int x, int top, int width)
    {
        var hit = Rect(parent, title, x, top, width, 44);
        Image(hit, Color.clear, true);
        var slider = hit.gameObject.AddComponent<UI.Slider>();
        var track = Rect(hit, "Track", 10, 19, width - 20, 6);
        Image(track, Rail, false, 3);
        var fill = Rect(track, "Fill", 0, 0, 0, 0);
        fill.pivot = Vector2.one * 0.5f;
        Image(fill, Mint, false, 3);
        var rail = Rect(hit, "HandleArea", 10, 12, width - 20, 20);
        var handle = Rect(rail, "Handle", 0, 0, 20, 0);
        handle.pivot = Vector2.one * 0.5f;
        slider.fillRect = fill;
        slider.handleRect = handle;
        Style(slider, Image(handle, White, false, 10));
        return slider;
    }

    void BuildPopulation()
    {
        var row = populationRow = Rect(toolbar, "Population", 0, 66, Width, 112);
        Image(Rect(row, "Divider", 16, 0, Width - 32, 1), Surface, false);
        requested = Counter("Requested", "CARS REQUESTED", 8, 6, 144, Mint);
        active = Counter("Active", "ACTIVE", 371, 6, 78, White);
        waiting = Counter("Waiting", "WAITING TO ENTER", 454, 6, 146, Amber);
        walkTarget = Counter("WalkTarget", "WALK-INS", 8, 58, 144, Mint);
        onFoot = Counter("OnFoot", "ON FOOT", 371, 58, 78, White);
        traffic = Slider(row, "TrafficSlider", 154, 7, 208);
        traffic.wholeNumbers = true;
        traffic.onValueChanged.AddListener(SetTraffic);
        pedestrians = Slider(row, "PedestrianSlider", 154, 59, 208);
        pedestrians.wholeNumbers = true;
        pedestrians.maxValue = CityPopulation.MaxWalkIns;
        pedestrians.onValueChanged.AddListener(SetWalkIns);
        var resetBox = Rect(row, "ResetPopulation", 468, 59, 118, 42);
        var reset = resetBox.gameObject.AddComponent<UI.Button>();
        Style(reset, Image(resetBox, Surface, true, 9));
        reset.onClick.AddListener(() =>
        {
            if (!TryPopulation(out _)) return;
            var settings = cityWorld.EntityManager.GetComponentData<TrafficSettings>(cityOwner);
            SetTraffic(settings.DistributedTarget > 0 ? settings.DistributedTarget : settings.MaxVehicles);
            SetWalkIns(CityPopulation.DefaultWalkIns);
        });
        Label(resetBox, "Label", "Default", 0, 0, 118, 42, 17, White);
        row.gameObject.SetActive(false);

        UI.Text Counter(string key, string caption, int x, int y, int width, Color color)
        {
            Label(row, key + "Caption", caption, x, y, width, 17, 13, Muted);
            return Label(row, key, "", x, y + 16, width, 28, 21, color);
        }
    }

    void ReleasePopulation()
    {
        if (cityWorld != null && cityWorld.IsCreated)
        {
            cars.Dispose();
            walkers.Dispose();
        }
        cityWorld = null;
        cityOwner = Entity.Null;
    }

    bool TryPopulation(out CityPopulation city)
    {
        city = default;
        var world = World.DefaultGameObjectInjectionWorld;
        if (world == null || !world.IsCreated) return false;
        var em = world.EntityManager;
        if (world != cityWorld || !em.Exists(cityOwner) || !em.HasComponent<TrafficVolume>(cityOwner))
        {
            ReleasePopulation();
            using var query = em.CreateEntityQuery(ComponentType.ReadOnly<CityPopulation>(),
                ComponentType.ReadOnly<TrafficVolume>(), ComponentType.ReadOnly<TrafficSettings>(),
                ComponentType.ReadOnly<TrafficDemand>());
            if (query.CalculateEntityCount() != 1) return false;
            cityWorld = world;
            cityOwner = query.GetSingletonEntity();
            cars = em.CreateEntityQuery(ComponentType.ReadOnly<Car>(), ComponentType.ReadOnly<VehicleState>());
            walkers = em.CreateEntityQuery(ComponentType.ReadOnly<PedestrianState>());
        }
        city = em.GetComponentData<CityPopulation>(cityOwner);
        return true;
    }

    static void ShowCount(UI.Text label, ref int previous, int value)
    {
        if (previous == value) return;
        previous = value;
        label.text = value.ToString(CultureInfo.InvariantCulture);
    }

    void RefreshPopulation()
    {
        bool loaded = TryPopulation(out var city);
        if (loaded != populationRow.gameObject.activeSelf)
        {
            populationRow.gameObject.SetActive(loaded);
            toolbar.sizeDelta = new Vector2(Width, loaded ? 178 : 68);
            hint.anchoredPosition = new Vector2(0, loaded ? -206 : -96);
        }
        if (!loaded) return;
        var em = cityWorld.EntityManager;
        int max = em.GetComponentData<TrafficSettings>(cityOwner).MaxVehicles;
        if (traffic.maxValue != max)
        {
            traffic.onValueChanged.RemoveListener(SetTraffic);
            traffic.maxValue = max;
            traffic.onValueChanged.AddListener(SetTraffic);
        }
        int target = em.GetComponentData<TrafficVolume>(cityOwner).Requested;
        int driving = cars.CalculateEntityCountWithoutFiltering();
        traffic.SetValueWithoutNotify(target);
        pedestrians.SetValueWithoutNotify(city.WalkTarget);
        ShowCount(requested, ref lastRequested, target);
        ShowCount(active, ref lastActive, driving);
        ShowCount(waiting, ref lastWaiting, WaitingToEnter(em, cityOwner, target, driving));
        ShowCount(walkTarget, ref lastWalkTarget, city.WalkTarget);
        ShowCount(onFoot, ref lastOnFoot, walkers.CalculateEntityCountWithoutFiltering());
    }

    public static int WaitingToEnter(EntityManager em, Entity owner, int target, int driving)
    {
        int bookings = 0;
        if (em.HasBuffer<DepartureGate>(owner))
            foreach (var gate in em.GetBuffer<DepartureGate>(owner, true))
                if (gate.Queue != Entity.Null && em.HasBuffer<VehicleOrder>(gate.Queue))
                    bookings += em.GetBuffer<VehicleOrder>(gate.Queue, true).Length - gate.Head;
        return em.GetComponentData<TrafficDemand>(owner).WaitingToEnter(target, driving, bookings);
    }

    void SetTraffic(float value)
    {
        if (!TryPopulation(out _)) return;
        int target = Mathf.Clamp(Mathf.RoundToInt(value), 0, (int)traffic.maxValue);
        cityWorld.EntityManager.SetComponentData(cityOwner, new TrafficVolume { Requested = target });
        nextPopulationRead = 0;
        traffic.SetValueWithoutNotify(target);
        ShowCount(requested, ref lastRequested, target);
    }

    void SetWalkIns(float value)
    {
        if (!TryPopulation(out var city)) return;
        city.WalkTarget = Mathf.Clamp(Mathf.RoundToInt(value), 0, CityPopulation.MaxWalkIns);
        cityWorld.EntityManager.SetComponentData(cityOwner, city);
        pedestrians.SetValueWithoutNotify(city.WalkTarget);
        ShowCount(walkTarget, ref lastWalkTarget, city.WalkTarget);
    }

    RectTransform Panel(RectTransform parent, string title, int top, int height)
    {
        var panel = Rect(parent, title, 0, top, Width, height);
        panel.anchorMin = panel.anchorMax = panel.pivot = new Vector2(0.5f, 1f);
        Image(panel, Slate, true, 14);
        var shadow = panel.gameObject.AddComponent<UI.Shadow>();
        shadow.effectDistance = new Vector2(0, -3);
        shadow.effectColor = new Color(0, 0, 0, 0.26f);
        return panel;
    }

    UI.Text Button(string title, string caption, int x, int width, bool primary, UnityEngine.Events.UnityAction action)
    {
        var box = Rect(toolbar, title, x, 12, width, 44);
        var face = Image(box, primary ? Mint : Surface, true, 9);
        var button = box.gameObject.AddComponent<UnityEngine.UI.Button>();
        Style(button, face);
        button.onClick.AddListener(action);
        return Label(box, "Label", caption, 0, 0, width, 44, 18, primary ? Ink : White);
    }

    static void Style(UI.Selectable control, UnityEngine.UI.Image face)
    {
        control.targetGraphic = face;
        // Left/right navigation uses the same legacy axes as A/D in flight.
        control.navigation = new UI.Navigation { mode = UI.Navigation.Mode.None };
        var colors = control.colors;
        colors.colorMultiplier = 1.15f;
        colors.normalColor = new Color(0.87f, 0.87f, 0.87f);
        colors.highlightedColor = Color.white;
        colors.pressedColor = new Color(0.67f, 0.67f, 0.67f);
        colors.fadeDuration = 0.1f;
        control.colors = colors;
    }

    UI.Text Label(RectTransform parent, string title, string value, int x, int top, int w, int h, int size, Color color)
    {
        var label = Rect(parent, title, x, top, w, h).gameObject.AddComponent<UI.Text>();
        label.font = font;
        label.fontSize = size;
        label.fontStyle = FontStyle.Bold;
        label.alignment = TextAnchor.MiddleCenter;
        label.raycastTarget = false;
        label.color = color;
        label.text = value;
        return label;
    }

    UnityEngine.UI.Image Image(RectTransform rect, Color tint, bool hit, float radius = 0)
    {
        var face = rect.gameObject.AddComponent<UnityEngine.UI.Image>();
        face.color = tint;
        face.raycastTarget = hit;
        if (radius > 0)
        {
            face.sprite = rounded;
            face.type = UnityEngine.UI.Image.Type.Sliced;
            face.pixelsPerUnitMultiplier = 16f / radius;
        }
        return face;
    }

    static RectTransform Rect(Transform parent, string title, int x, int top, int width, int height)
    {
        var rect = (RectTransform)new GameObject(title, typeof(RectTransform)).transform;
        rect.SetParent(parent, false);
        rect.anchorMin = rect.anchorMax = rect.pivot = Vector2.up;
        rect.sizeDelta = new Vector2(width, height);
        rect.anchoredPosition = new Vector2(x, -top);
        return rect;
    }

    // A single nine-slice sprite gives the panel, buttons, rail and thumb crisp corners.
    static Sprite MakeRoundedSprite()
    {
        var texture = new Texture2D(34, 34, TextureFormat.RGBA32, false) { wrapMode = TextureWrapMode.Clamp };
        for (int y = 0; y < 34; ++y)
        for (int x = 0; x < 34; ++x)
        {
            var v = new Vector2(Mathf.Max(0, Mathf.Abs(x - 16.5f) - 1), Mathf.Max(0, Mathf.Abs(y - 16.5f) - 1));
            texture.SetPixel(x, y, new Color(1, 1, 1, Mathf.Clamp01(16.5f - v.magnitude)));
        }
        texture.Apply(false, true);
        return Sprite.Create(texture, new UnityEngine.Rect(0, 0, 34, 34), Vector2.one * 0.5f,
            100, 0, SpriteMeshType.FullRect, Vector4.one * 16f);
    }
}

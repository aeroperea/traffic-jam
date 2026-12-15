#if UNITY_INCLUDE_TESTS
using NUnit.Framework;
using UnityEngine;

public class TrafficViewControlsTests
{
    GameObject cameraObject;
    Camera view;
    TrafficViewControls controls;
    float originalScale;

    [SetUp]
    public void CreateCamera()
    {
        originalScale = Time.timeScale;
        cameraObject = new GameObject("Traffic camera test");
        cameraObject.SetActive(false);
        view = cameraObject.AddComponent<Camera>();
        view.orthographic = true;
        view.orthographicSize = 47f;
        view.transform.SetPositionAndRotation(new Vector3(90, 107, 5), Quaternion.Euler(77, 0, 0));
        controls = cameraObject.AddComponent<TrafficViewControls>();
    }

    [TearDown]
    public void Restore()
    {
        Time.timeScale = originalScale;
        Object.DestroyImmediate(cameraObject);
    }

    [Test]
    public void PauseResumesChosenSpeedWithoutChangingFixedOrCaptureStep()
    {
        float step = Time.fixedDeltaTime, capture = Time.captureDeltaTime;
        controls.SetSpeed(2.5f);
        controls.TogglePause();
        Assert.AreEqual(0f, Time.timeScale);
        controls.TogglePause();
        Assert.AreEqual(2.5f, Time.timeScale);
        controls.SetSpeed(8f);
        Assert.AreEqual(5f, Time.timeScale);
        controls.SetSpeed(-1f);
        Assert.AreEqual(0f, Time.timeScale);
        controls.SetSpeed(1f);
        Assert.AreEqual(1f, Time.timeScale);
        Assert.AreEqual(step, Time.fixedDeltaTime);
        Assert.AreEqual(capture, Time.captureDeltaTime);
        controls.ResetControls();
        Assert.AreEqual(originalScale, Time.timeScale);
    }

    [Test]
    public void ResetLeavesExternalTimeChangesAlone()
    {
        controls.SetSpeed(2f);
        Time.timeScale = 0.75f;
        controls.ResetControls();
        Assert.AreEqual(0.75f, Time.timeScale);
    }

    [Test]
    public void PausedFlightMovesAndLooksThenRestoresTheMapExactly()
    {
        var position = view.transform.position;
        var rotation = view.transform.rotation;
        controls.SetSpeed(0f);
        controls.ToggleCamera();
        Assert.IsTrue(controls.IsFlying);
        Assert.IsFalse(view.orthographic);
        var start = view.transform.position;
        var heading = view.transform.rotation;
        controls.FlightStep(Vector3.forward, new Vector2(30, 12), false, 0.1f);
        Assert.Greater(Vector3.Distance(start, view.transform.position), 1f);
        Assert.Greater(Quaternion.Angle(heading, view.transform.rotation), 10f);
        Assert.AreEqual(0f, Time.timeScale);
        controls.SetFlyMode(true);
        controls.ToggleCamera();
        controls.FlightStep(Vector3.up, Vector2.one, true, 1f);
        Assert.IsTrue(view.orthographic);
        Assert.AreEqual(47f, view.orthographicSize);
        Assert.AreEqual(position, view.transform.position);
        Assert.Less(Quaternion.Angle(rotation, view.transform.rotation), 0.01f);
    }

    [Test]
    public void FlightNormalizesDiagonalsBoostsAndStopsAboveTheStreet()
    {
        controls.SetFlyMode(true);
        var start = view.transform.position;
        controls.FlightStep(Vector3.right, Vector2.zero, false, 0.1f);
        var after = view.transform.position;
        controls.FlightStep(Vector3.right + Vector3.forward, Vector2.zero, true, 0.1f);
        Assert.AreEqual(3f * Vector3.Distance(start, after), Vector3.Distance(after, view.transform.position), 0.001f);
        controls.FlightStep(Vector3.down, Vector2.zero, true, 10f);
        Assert.Greater(view.transform.position.y, 0f);
        controls.ResetControls();
        Assert.IsFalse(controls.IsFlying);
        Assert.IsTrue(view.orthographic);
    }
}
#endif

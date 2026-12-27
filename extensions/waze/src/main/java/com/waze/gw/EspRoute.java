package com.waze.gw;

import android.bluetooth.BluetoothGatt;
import android.bluetooth.BluetoothGattCharacteristic;
import android.bluetooth.BluetoothGattDescriptor;
import android.bluetooth.BluetoothGattService;
import android.os.SystemClock;
import android.util.Log;
import java.util.List;
import java.util.UUID;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/**
 * Gui net tuyen duong dang di cua Waze sang man hinh xe qua BLE, song song voi HLP/1.
 *
 * Vao:  onRoute / onCleared / onMatched (Gateway), onFrame (BleGattHudTransport.sendFrame),
 *       onWritten / onDescriptor / onNotify (callback GATT).
 * Ra:   goi nhi phan tren characteristic ...0004. Chi gui khi characteristic do co ca
 *       WRITE_NO_RESPONSE va NOTIFY (firmware ManHinhXe); thiet bi HLP khac khong bi anh huong.
 *
 * Moi ham goi tu Waze deu nuot loi: loi o day khong duoc lam hong chi duong.
 */
final class EspRoute {
    private static final String TAG = "WazeEspRoute";
    private static final UUID SERVICE = UUID.fromString("8a7e0001-4d6e-4c48-9a9d-484c504c0001");
    private static final UUID MAP = UUID.fromString("8a7e0004-4d6e-4c48-9a9d-484c504c0001");
    private static final UUID CCCD = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");

    static final long TICK_MS = 250, POSE_REPEAT_MS = 1000, POSE_MIN_MS = 400, POSE_FROZEN_MS = 2500, POSE_LOST_MS = 10000;
    static final long ACK_TIMEOUT_MS = 5000, RETRY_PAUSE_MS = 5000, IDLE_STOP_MS = 30000;
    static final long WRITE_TIMEOUT_MS = 3000;
    static final double REANCHOR_M = 350, REANCHOR_ROADS_M = 150;
    static final long ROADS_FIRST_MS = 1500, ROADS_AGAIN_MS = 8000;   // gui lai khi biet them duong

    private static final class Route {
        final int[] lat, lon;   // do x 1e6

        Route(int[] lat, int[] lon) {
            this.lat = lat;
            this.lon = lon;
        }
    }

    private static final class Pose {
        final int lat, lon;     // do x 1e7
        final double heading, speed;
        final long at;

        Pose(int lat, int lon, double heading, double speed, long at) {
            this.lat = lat;
            this.lon = lon;
            this.heading = heading;
            this.speed = speed;
            this.at = at;
        }
    }

    private static volatile Route route;
    private static volatile Pose pose;
    private static volatile BleGattHudTransport transport;
    private static volatile CountDownLatch opLatch;
    private static volatile int opStatus;
    private static volatile int ackSid = -1, ackState;
    private static double lastHeading;

    private static final Object THREAD_LOCK = new Object();
    private static Thread worker;

    // Trang thai phien, chi luong worker dung
    private static BluetoothGatt gatt;
    private static BluetoothGattCharacteristic map;
    private static boolean ackOn, shown;
    private static int maxLen, sid, waitSid, tries;
    private static long ackDeadline, sceneNotBefore, poseSentAt;
    private static Route sceneRoute;
    private static Pose poseSent;
    private static int anchorLat, anchorLon, sceneRoads;
    private static long sceneAt;

    private EspRoute() {
    }

    // ---------------- tu Waze ----------------

    /** NavigationRoute moi (bat dau dan duong hoac tinh lai tuyen); null = het tuyen. */
    static void onRoute(Object navigationRoute) {
        try {
            if (navigationRoute == null) {
                route = null;
                return;
            }
            Object geometry = call(navigationRoute, "getGeometry");
            List<?> points = geometry == null ? null : (List<?>) call(geometry, "getPositionList");
            int n = points == null ? 0 : points.size();
            if (n < 2) {
                Log.w(TAG, "tuyen khong co hinh dang (" + n + " diem)");
                route = null;
                return;
            }
            int[] lat = new int[n], lon = new int[n];
            java.lang.reflect.Method getLat = points.get(0).getClass().getMethod("getLatitude");
            java.lang.reflect.Method getLon = points.get(0).getClass().getMethod("getLongitude");
            for (int i = 0; i < n; i++) {
                lat[i] = ((Number) getLat.invoke(points.get(i))).intValue();
                lon[i] = ((Number) getLon.invoke(points.get(i))).intValue();
            }
            route = new Route(lat, lon);
            Log.i(TAG, "tuyen moi: " + n + " diem");
        } catch (Throwable t) {
            route = null;
            Log.w(TAG, "khong doc duoc tuyen", t);
        }
    }

    static void onCleared() {
        route = null;
    }

    /** ProviderPosition: uu tien vi tri Waze da khop vao duong. */
    static void onMatched(Object position) {
        try {
            if (position == null) {
                return;
            }
            Object at = null;
            Object matched = call(position, "getMatcherInfo");
            if (matched != null && Boolean.TRUE.equals(call(matched, "hasPosition"))) {
                at = call(matched, "getPosition");
            }
            if (at == null && Boolean.TRUE.equals(call(position, "hasPosition"))) {
                at = call(position, "getPosition");
            }
            if (at == null) {
                return;
            }
            int lat = ((Number) call(at, "getLatitude")).intValue(), lon = ((Number) call(at, "getLongitude")).intValue();
            if ((lat == 0 && lon == 0) || Math.abs(lat) > 90000000 || Math.abs(lon) > 180000000) {
                return;
            }
            String units = Gateway.hudUnits;
            double speed = Math.max(0, Gateway.hudSpeed) * (units != null && units.startsWith("mph") ? 0.44704 : 1 / 3.6);
            Route r = route;
            double heading = Double.NaN;
            if (speed < 1.5) {
                // Dung hoac bo cham: huong GPS nhay lung tung, lay huong cua tuyen, khong co thi giu huong cu
                if (r != null) {
                    heading = EspScene.routeHeading(r.lat, r.lon, lat * 10, lon * 10, 25);
                }
            } else {
                Object steering = call(position, "getSteering");
                if (steering instanceof Number) {
                    heading = ((Number) steering).doubleValue();
                }
            }
            if (!Double.isNaN(heading)) {
                lastHeading = heading;
            }
            pose = new Pose(lat * 10, lon * 10, lastHeading, speed, SystemClock.elapsedRealtime());
        } catch (Throwable t) {
            Log.w(TAG, "khong doc duoc vi tri: " + t);
        }
    }

    // ---------------- tu lop BLE ----------------

    /** Goi moi khi HLP sap gui mot khung: ket noi dang song. */
    static void onFrame(BleGattHudTransport t) {
        transport = t;
        synchronized (THREAD_LOCK) {
            if (worker == null) {
                worker = new Thread(EspRoute::loop, "esp-route");
                worker.setDaemon(true);
                worker.start();
            }
        }
    }

    static void onWritten(BluetoothGattCharacteristic c, int status) {
        if (c != null && MAP.equals(c.getUuid())) {
            finish(status);
        }
    }

    static void onDescriptor(BluetoothGattDescriptor d, int status) {
        if (d != null && d.getCharacteristic() != null && MAP.equals(d.getCharacteristic().getUuid())) {
            finish(status);
        }
    }

    static void onNotify(BluetoothGattCharacteristic c, byte[] value) {
        if (c == null || !MAP.equals(c.getUuid())) {
            return;
        }
        byte[] v = value != null ? value : c.getValue();
        if (v != null && v.length >= 3 && (v[0] & 0xFF) == EspScene.OP_ACK) {
            ackState = v[2] & 0xFF;
            ackSid = v[1] & 0xFF;
        }
    }

    private static Object call(Object target, String getter) throws ReflectiveOperationException {
        return target.getClass().getMethod(getter).invoke(target);
    }

    private static void finish(int status) {
        CountDownLatch l = opLatch;
        if (l != null) {
            opStatus = status;
            l.countDown();
        }
    }

    // ---------------- luong gui ----------------

    private static void loop() {
        long aliveAt = SystemClock.elapsedRealtime();
        while (true) {
            try {
                Thread.sleep(TICK_MS);
                BleGattHudTransport t = transport;
                long now = SystemClock.elapsedRealtime();
                if (t != null && t.connected) {
                    aliveAt = now;
                    step(t, now);
                } else if (now - aliveAt > IDLE_STOP_MS) {
                    synchronized (THREAD_LOCK) {
                        BleGattHudTransport again = transport;
                        if (again == null || !again.connected) {
                            transport = null;
                            gatt = null;
                            map = null;
                            worker = null;
                            return;
                        }
                    }
                }
            } catch (InterruptedException e) {
                // khong ai ngat luong nay; bo qua
            } catch (Throwable e) {
                Log.w(TAG, "loi gui tuyen, se thu lai", e);
                sceneRoute = null;
                sceneNotBefore = SystemClock.elapsedRealtime() + RETRY_PAUSE_MS;
            }
        }
    }

    private static void step(BleGattHudTransport t, long now) throws InterruptedException {
        BluetoothGatt g = t.gatt;
        if (g == null) {
            return;
        }
        if (g != gatt) {
            open(t, g);
        }
        if (map == null) {
            return;
        }
        Route r = Gateway.hudNavigating ? route : null;
        if (r == null) {
            if (shown && write(t, EspScene.clear())) {
                shown = false;
                sceneRoute = null;
                waitSid = -1;
            }
            return;
        }
        checkAck(now);
        Pose p = pose;
        if (p == null || now - p.at > POSE_LOST_MS) {
            return;   // khong co vi tri: firmware tu an ban do sau 3 s
        }
        EspRoads.step(p.lat, p.lon, p.heading, now);
        if (now >= sceneNotBefore && waitSid < 0 && sceneDue(r, p, now)) {
            sendScene(t, r, p);
        }
        sendPose(t, SystemClock.elapsedRealtime());
    }

    private static boolean sceneDue(Route r, Pose p, long now) {
        if (r != sceneRoute) {
            return true;
        }
        boolean roads = !EspRoads.lines().isEmpty();
        if (EspScene.distance(anchorLat, anchorLon, p.lat, p.lon) > (roads ? REANCHOR_ROADS_M : REANCHOR_M)) {
            return true;
        }
        // Biet them duong: cho do xong mot vong, nhung khong cho qua lau
        long age = now - sceneAt;
        return EspRoads.version() != sceneRoads && (EspRoads.settled() && age > ROADS_FIRST_MS || age > ROADS_AGAIN_MS);
    }

    private static void sendPose(BleGattHudTransport t, long now) throws InterruptedException {
        Pose p = pose;
        if (p == null || now - p.at > POSE_LOST_MS) {
            return;
        }
        boolean fresh = p != poseSent;
        if (now - poseSentAt >= (fresh ? POSE_MIN_MS : POSE_REPEAT_MS)) {
            // Mat cap nhat lau: gui toc do 0 de ESP khong tu doan xe chay tiep
            if (write(t, EspScene.pos(p.lat, p.lon, p.heading, now - p.at > POSE_FROZEN_MS ? 0 : p.speed))) {
                poseSent = p;
                poseSentAt = now;
            }
        }
    }

    private static void open(BleGattHudTransport t, BluetoothGatt g) throws InterruptedException {
        gatt = g;
        map = null;
        ackOn = shown = false;
        sceneRoute = null;
        poseSent = null;
        waitSid = -1;
        tries = 0;
        sceneNotBefore = poseSentAt = 0;
        BluetoothGattService s = g.getService(SERVICE);
        BluetoothGattCharacteristic c = s == null ? null : s.getCharacteristic(MAP);
        int need = BluetoothGattCharacteristic.PROPERTY_WRITE_NO_RESPONSE | BluetoothGattCharacteristic.PROPERTY_NOTIFY;
        if (c == null || (c.getProperties() & need) != need) {
            Log.i(TAG, "man hinh nay khong nhan ban do, bo qua");
            return;
        }
        // Firmware nhan toi da 256 byte/goi; 180 nhu app ManHinhXe
        maxLen = Math.max(20, Math.min(180, t.mtu - 3));
        BluetoothGattDescriptor d = c.getDescriptor(CCCD);
        if (d != null && g.setCharacteristicNotification(c, true)) {
            ackOn = operate(t, g, () -> {
                d.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
                return g.writeDescriptor(d);
            });
        }
        map = c;
        Log.i(TAG, "man hinh nhan ban do, goi toi da " + maxLen + " byte, ack=" + ackOn);
    }

    private static void sendScene(BleGattHudTransport t, Route r, Pose p) throws InterruptedException {
        sid = (sid + 1) & 0xFF;
        List<byte[]> packets = EspScene.build(sid, r.lat, r.lon, EspRoads.lines(), p.lat, p.lon, maxLen);
        sceneRoads = EspRoads.version();
        long t0 = SystemClock.elapsedRealtime();
        ackSid = -1;
        int bytes = 0;
        for (byte[] packet : packets) {
            if (!write(t, packet)) {
                retryLater();
                return;
            }
            bytes += packet.length;
            sendPose(t, SystemClock.elapsedRealtime());   // gui nhieu goi mat ca giay: van giu nhip vi tri
        }
        sceneAt = SystemClock.elapsedRealtime();
        shown = true;
        sceneRoute = r;
        anchorLat = p.lat;
        anchorLon = p.lon;
        if (ackOn) {
            waitSid = sid;
            ackDeadline = SystemClock.elapsedRealtime() + ACK_TIMEOUT_MS;
        }
        Log.i(TAG, "gui tuyen sid=" + sid + " goi=" + packets.size() + " byte=" + bytes + " mat " + (sceneAt - t0) + " ms");
    }

    private static void checkAck(long now) {
        if (waitSid < 0) {
            return;
        }
        if (ackSid == waitSid) {
            waitSid = -1;
            if (ackState == 1 || ackState == 3) {   // thieu goi / chua BEGIN; 2 (tran) van dung duoc
                Log.w(TAG, "man hinh bao thieu goi, trang thai " + ackState);
                retryLater();
            } else {
                tries = 0;
            }
        } else if (now > ackDeadline) {
            waitSid = -1;
            Log.w(TAG, "khong thay man hinh xac nhan");
            retryLater();
        }
    }

    private static void retryLater() {
        sceneRoute = null;
        if (++tries >= 3) {
            tries = 0;
            sceneNotBefore = SystemClock.elapsedRealtime() + RETRY_PAUSE_MS;
        }
    }

    private interface Op {
        boolean start();
    }

    private static boolean write(BleGattHudTransport t, byte[] data) throws InterruptedException {
        BluetoothGatt g = gatt;
        BluetoothGattCharacteristic c = map;
        return operate(t, g, () -> {
            c.setWriteType(BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE);
            c.setValue(data);
            return g.writeCharacteristic(c);
        });
    }

    /** Android chi cho 1 thao tac GATT mot luc, nen dung chung khoa ghi voi HLP va cho callback. */
    private static boolean operate(BleGattHudTransport t, BluetoothGatt g, Op op) throws InterruptedException {
        synchronized (t.writeLock) {
            if (!t.connected || t.gatt != g) {
                return false;
            }
            CountDownLatch l = new CountDownLatch(1);
            opLatch = l;
            try {
                return op.start() && l.await(WRITE_TIMEOUT_MS, TimeUnit.MILLISECONDS) && opStatus == BluetoothGatt.GATT_SUCCESS;
            } finally {
                opLatch = null;
            }
        }
    }
}

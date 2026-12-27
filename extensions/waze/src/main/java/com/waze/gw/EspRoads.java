package com.waze.gw;

import android.os.SystemClock;
import android.util.Log;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

/**
 * Hinh cac duong quanh xe, lay tu ban do san co cua Waze (khong tai them gi).
 *
 * Waze chi cho hoi "duong gan diem nay nhat", nen ta hoi theo luoi o vuong STEP_M quanh xe va nho lai.
 * Ham goc phai chay tren luong native cua Waze: moi nhip chi chiem toi da BUDGET_NS roi tra luong lai.
 * Tru phan chay trong runnable, moi thu o day chi luong esp-route dung.
 */
final class EspRoads {
    private static final String TAG = "WazeEspRoute";
    static final double STEP_M = 30, RADIUS_M = 450, AHEAD_M = 120, KEEP_M = 1500;
    static final long BUDGET_NS = 6_000_000, EMPTY_RETRY_MS = 20000, POST_TIMEOUT_MS = 15000;
    static final int MAX_BATCH = 120, MAX_CELLS = 6000;

    interface Source {
        /** Dua viec vao luong native cua Waze. */
        boolean post(Runnable r) throws Exception;

        /** Goi tren luong native; do x 1e6. */
        byte[] nearest(int lat, int lon) throws Exception;

        Line decode(byte[] data) throws Exception;
    }

    static final class Line {
        final long id;
        final int[] lat, lon;   // do x 1e6

        Line(long id, int[] lat, int[] lon) {
            this.id = id;
            this.lat = lat;
            this.lon = lon;
        }
    }

    private static final class Batch {
        long[] cells;
        int[] lat, lon;
        byte[][] found;
        volatile int done = -1;   // so diem da hoi; -1 = chua xong
        volatile Throwable error;
        long posted, nanos, worst;
    }

    static Source source;
    private static boolean off;
    private static Batch pending;
    private static final Map<Long, Long> cells = new HashMap<>();   // o -> 0 da co duong, >0 thoi diem hoi ma khong co
    private static final Map<Long, Line> lines = new HashMap<>();
    private static double[][] offsets;
    private static int version;
    private static long probes, nanos, worst, reportAt;
    private static boolean settled;

    private EspRoads() {
    }

    static int version() {
        return version;
    }

    /** Da do het cac o quanh xe. */
    static boolean settled() {
        return settled || off;
    }

    static Collection<Line> lines() {
        return lines.values();
    }

    /** Goi moi nhip khi dang dan duong. Loi o day chi lam mat duong xung quanh, khong anh huong net tuyen. */
    static void step(int latE7, int lonE7, double heading, long now) {
        if (off) {
            return;
        }
        try {
            if (source == null) {
                source = waze();
            }
            if (pending != null) {
                if (pending.done < 0) {
                    if (now - pending.posted > POST_TIMEOUT_MS) {
                        disable("luong Waze khong tra loi", null);
                    }
                    return;
                }
                Batch b = pending;
                pending = null;
                if (b.error != null) {
                    disable("ham tim duong loi", b.error);
                    return;
                }
                take(b, now);
            }
            ask(latE7, lonE7, heading, now);
        } catch (Throwable t) {
            disable("khong lay duoc duong xung quanh", t);
        }
    }

    private static void disable(String why, Throwable t) {
        off = true;
        pending = null;
        Log.w(TAG, why + ", chi gui net tuyen", t);
    }

    private static void ask(int latE7, int lonE7, double heading, long now) throws Exception {
        // Buoc kinh do doi theo tung do vi do, nen luoi dung yen khi xe chay
        double m = EspScene.M_PER_DEG * 1e-6;
        double stepLat = STEP_M / m, stepLon = STEP_M / (m * Math.cos(Math.toRadians(latE7 / 10000000)));
        double h = Math.toRadians(heading);
        long ci = Math.round((latE7 / 10.0 + AHEAD_M * Math.cos(h) / m) / stepLat);
        long cj = Math.round((lonE7 / 10.0 + AHEAD_M * Math.sin(h) * stepLon / STEP_M) / stepLon);
        if (cells.size() > MAX_CELLS) {
            trim(latE7, lonE7);
        }
        if (offsets == null) {
            offsets = circle((int) (RADIUS_M / STEP_M));
        }
        Batch b = new Batch();
        b.cells = new long[MAX_BATCH];
        b.lat = new int[MAX_BATCH];
        b.lon = new int[MAX_BATCH];
        int n = 0;
        for (double[] o : offsets) {
            long i = ci + (long) o[0], j = cj + (long) o[1];
            long key = i << 32 | (j & 0xFFFFFFFFL);
            Long seen = cells.get(key);
            if (seen != null && (seen == 0 || now - seen < EMPTY_RETRY_MS)) {
                continue;
            }
            b.cells[n] = key;
            b.lat[n] = (int) Math.round(i * stepLat);
            b.lon[n] = (int) Math.round(j * stepLon);
            if (++n == MAX_BATCH) {
                break;
            }
        }
        settled = n == 0;
        if (settled) {
            return;
        }
        final int count = n;
        final Source s = source;
        b.found = new byte[n][];
        b.posted = now;
        boolean ok = s.post(() -> {
            int k = 0;
            try {
                long t0 = System.nanoTime(), t = t0;
                while (k < count && t - t0 < BUDGET_NS) {
                    b.found[k] = s.nearest(b.lat[k], b.lon[k]);
                    k++;
                    long t1 = System.nanoTime();
                    b.worst = Math.max(b.worst, t1 - t);
                    t = t1;
                }
                b.nanos = t - t0;
            } catch (Throwable e) {
                b.error = e;
            }
            b.done = k;
        });
        if (ok) {
            pending = b;
        }
    }

    private static void take(Batch b, long now) throws Exception {
        int before = lines.size();
        for (int k = 0; k < b.done; k++) {
            Line l = b.found[k] == null || b.found[k].length == 0 ? null : source.decode(b.found[k]);
            if (l == null || l.lat.length < 2) {
                cells.put(b.cells[k], Math.max(1, now));
                continue;
            }
            cells.put(b.cells[k], 0L);
            if (!lines.containsKey(l.id)) {
                lines.put(l.id, l);
                if (lines.size() == 1) {
                    Log.i(TAG, "duong dau tien cach diem hoi " + Math.round(EspScene.distance(b.lat[k] * 10, b.lon[k] * 10, l.lat[0] * 10, l.lon[0] * 10)) + " m, " + l.lat.length + " diem");
                }
            }
        }
        if (lines.size() != before) {
            version++;
        }
        probes += b.done;
        nanos += b.nanos;
        worst = Math.max(worst, b.worst);
        if (now - reportAt > 5000 && probes > 0) {
            reportAt = now;
            Log.i(TAG, "do duong: " + probes + " lan hoi, tb " + nanos / probes / 1000 + " us, lau nhat " + worst / 1000 + " us, " + lines.size() + " doan duong, " + cells.size() + " o");
        }
    }

    /** Bo cac o va doan duong da o xa. */
    private static void trim(int latE7, int lonE7) {
        for (Iterator<Line> it = lines.values().iterator(); it.hasNext(); ) {
            Line l = it.next();
            int mid = l.lat.length / 2;
            if (EspScene.distance(latE7, lonE7, l.lat[mid] * 10, l.lon[mid] * 10) > KEEP_M) {
                it.remove();
            }
        }
        double m = EspScene.M_PER_DEG * 1e-6;
        double stepLat = STEP_M / m, stepLon = STEP_M / (m * Math.cos(Math.toRadians(latE7 / 10000000)));
        // Giu o trong nua khoang cach giu duong, de khong co o "da do" ma duong cua no vua bi bo
        cells.keySet().removeIf(key -> EspScene.distance(latE7, lonE7, (int) ((key >> 32) * stepLat * 10), (int) ((int) (long) key * stepLon * 10)) > KEEP_M / 2);
    }

    private static double[][] circle(int r) {
        List<double[]> out = new ArrayList<>();
        for (int i = -r; i <= r; i++) {
            for (int j = -r; j <= r; j++) {
                if (i * i + j * j <= r * r) {
                    out.add(new double[]{i, j});
                }
            }
        }
        out.sort((a, b) -> Double.compare(a[0] * a[0] + a[1] * a[1], b[0] * b[0] + b[1] * b[1]));
        return out.toArray(new double[0][]);
    }

    /** Lop cua Waze goi bang reflection nhu phan con lai cua mod (bo patch bien dich khong co Waze). */
    private static Source waze() throws Exception {
        Class<?> looperClass = Class.forName("com.waze.native_managers.WazeNativeLooperDispatcher");
        Class<?> resolverClass = Class.forName("com.waze.map.MapLineResolverNativeManager");
        Class<?> lineClass = Class.forName("com.waze.jni.protos.map.MapLine");
        Class<?> positionClass = Class.forName("com.waze.jni.protos.Position$IntPosition");
        final Object looper = WazeKoin.get(looperClass);
        if (looper == null) {
            throw new IllegalStateException("khong thay luong native cua Waze");
        }
        final Object resolver = resolverClass.getConstructor(looperClass).newInstance(looper);
        final Method post = looperClass.getMethod("d", Runnable.class);
        final Method nearest = resolverClass.getMethod("findNearestLineNTV", int.class, int.class);
        final Method parse = lineClass.getMethod("parseFrom", byte[].class);
        final Method tile = lineClass.getMethod("getTileId"), line = lineClass.getMethod("getLineId");
        final Method count = lineClass.getMethod("getPositionsCount"), at = lineClass.getMethod("getPositions", int.class);
        final Method getLat = positionClass.getMethod("getLatitude"), getLon = positionClass.getMethod("getLongitude");
        return new Source() {
            @Override
            public boolean post(Runnable r) throws Exception {
                return (Boolean) post.invoke(looper, r);
            }

            @Override
            public byte[] nearest(int lat, int lon) throws Exception {
                return (byte[]) nearest.invoke(resolver, lat, lon);
            }

            @Override
            public Line decode(byte[] data) throws Exception {
                Object m = parse.invoke(null, (Object) data);
                int n = (Integer) count.invoke(m);
                int[] lat = new int[n], lon = new int[n];
                for (int i = 0; i < n; i++) {
                    Object p = at.invoke(m, i);
                    lat[i] = (Integer) getLat.invoke(p);
                    lon[i] = (Integer) getLon.invoke(p);
                }
                return new Line((long) (Integer) tile.invoke(m) << 32 | ((Integer) line.invoke(m) & 0xFFFFFFFFL), lat, lon);
            }
        };
    }
}

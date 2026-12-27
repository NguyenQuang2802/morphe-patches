package com.waze.gw;

import java.io.ByteArrayOutputStream;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Ma hoa tuyen duong thanh goi nhi phan cho characteristic ...0004 cua firmware ManHinhXe
 * (xem ManHinhXe/README.md, muc "Ban do", va main/map_data.c). Khong dung API Android de kiem tra duoc tren PC.
 */
final class EspScene {
    static final int OP_BEGIN = 0x01, OP_POLY = 0x02, OP_END = 0x03, OP_POS = 0x10, OP_CLEAR = 0x11, OP_ACK = 0x83;
    static final int CLS_MINOR = 0, CLS_ROUTE = 2;
    static final int MAX_POLY = 160, MAX_PTS = 1536;   // gioi han trong main/map_data.h
    static final double M_PER_DEG = 111319.49;         // phai trung main/map_data.c
    static final double RADIUS_M = 700, ROADS_RADIUS_M = 450, ROADS_TOLERANCE_M = 2.5;
    static final int MAX_ROAD_POLY = 120;              // chan thoi gian gui BLE
    private static final double[] TOLERANCES = {3, 6, 12, 25};

    private EspScene() {
    }

    /** Tuyen (do x 1e6) va cac duong quanh do, cat quanh diem neo (do x 1e7) -> BEGIN, cac POLY, END. */
    static List<byte[]> build(int sid, int[] latE6, int[] lonE6, Collection<EspRoads.Line> roads, int anchorLatE7, int anchorLonE7, int maxLen) {
        double mLat = M_PER_DEG * 1e-7;
        double mLon = mLat * Math.cos(Math.toRadians(anchorLatE7 * 1e-7));
        List<double[]> line = new ArrayList<>(latE6.length);
        for (int i = 0; i < latE6.length; i++) {
            line.add(new double[]{(lonE6[i] * 10L - anchorLonE7) * mLon, (latE6[i] * 10L - anchorLatE7) * mLat});
        }
        List<List<double[]>> parts = clipCircle(line, RADIUS_M);
        List<byte[]> polys = Collections.emptyList();
        int used = 0;
        for (double tol : TOLERANCES) {
            polys = new ArrayList<>();
            int points = 0;
            for (List<double[]> part : parts) {
                List<int[]> p = round(simplify(part, tol));
                if (p.size() < 2) {
                    continue;
                }
                List<byte[]> packets = polyPackets(sid, CLS_ROUTE, p, maxLen);
                polys.addAll(packets);
                points += p.size() + packets.size() - 1;   // manh noi nhau lap lai 1 diem
            }
            used = points;
            if (polys.size() <= MAX_POLY && points <= MAX_PTS) {
                break;
            }
        }
        if (polys.size() > MAX_POLY) {
            polys = polys.subList(0, MAX_POLY);
        }
        addRoads(polys, used, sid, roads, anchorLatE7, anchorLonE7, mLat, mLon, maxLen);
        List<byte[]> out = new ArrayList<>(polys.size() + 2);
        byte[] begin = new byte[10];
        begin[0] = OP_BEGIN;
        begin[1] = (byte) sid;
        i32(begin, 2, anchorLatE7);
        i32(begin, 6, anchorLonE7);
        out.add(begin);
        out.addAll(polys);
        out.add(new byte[]{OP_END, (byte) sid, (byte) polys.size(), (byte) (polys.size() >> 8)});
        return out;
    }

    /** Them duong xung quanh, gan truoc, den khi het cho trong bo dem cua ESP. */
    private static void addRoads(List<byte[]> polys, int used, int sid, Collection<EspRoads.Line> roads, int latE7, int lonE7, double mLat, double mLon, int maxLen) {
        List<List<double[]>> near = new ArrayList<>();
        for (EspRoads.Line chain : join(roads)) {
            List<double[]> xy = new ArrayList<>(chain.lat.length);
            for (int i = 0; i < chain.lat.length; i++) {
                xy.add(new double[]{(chain.lon[i] * 10L - lonE7) * mLon, (chain.lat[i] * 10L - latE7) * mLat});
            }
            near.addAll(clipCircle(xy, ROADS_RADIUS_M));
        }
        Map<List<double[]>, Double> far = new java.util.IdentityHashMap<>();
        double[] zero = {0, 0};
        for (List<double[]> part : near) {
            double best = Double.MAX_VALUE;
            for (int i = 0; i + 1 < part.size(); i++) {
                best = Math.min(best, segDist(zero, part.get(i), part.get(i + 1)));
            }
            far.put(part, best);
        }
        near.sort((a, b) -> Double.compare(far.get(a), far.get(b)));
        int room = Math.min(MAX_POLY - polys.size(), MAX_ROAD_POLY);
        for (List<double[]> part : near) {
            List<int[]> p = round(simplify(part, ROADS_TOLERANCE_M));
            if (p.size() < 2) {
                continue;
            }
            List<byte[]> packets = polyPackets(sid, CLS_MINOR, p, maxLen);
            int points = p.size() + packets.size() - 1;
            if (packets.size() > room || used + points > MAX_PTS) {
                break;
            }
            polys.addAll(packets);
            room -= packets.size();
            used += points;
        }
    }

    /** Noi cac doan duong chung dau mut thanh duong dai de it goi hon. */
    static List<EspRoads.Line> join(Collection<EspRoads.Line> roads) {
        Map<Long, List<EspRoads.Line>> ends = new HashMap<>();
        for (EspRoads.Line l : roads) {
            int z = l.lat.length - 1;
            ends.computeIfAbsent(node(l, 0), k -> new ArrayList<>()).add(l);
            ends.computeIfAbsent(node(l, z), k -> new ArrayList<>()).add(l);
        }
        java.util.Set<Long> done = new java.util.HashSet<>();
        List<EspRoads.Line> out = new ArrayList<>();
        for (EspRoads.Line first : roads) {
            if (!done.add(first.id)) {
                continue;
            }
            java.util.ArrayDeque<int[]> pts = new java.util.ArrayDeque<>();
            for (int i = 0; i < first.lat.length; i++) {
                pts.addLast(new int[]{first.lat[i], first.lon[i]});
            }
            for (int side = 0; side < 2; side++) {
                while (true) {
                    int[] tip = side == 0 ? pts.peekLast() : pts.peekFirst();
                    int[] prev = second(pts, side);
                    EspRoads.Line next = null;
                    boolean flip = false;
                    double best = 0;   // cos goc re: noi vao nhanh di thang nhat
                    for (EspRoads.Line l : ends.getOrDefault(node(tip[0], tip[1]), Collections.emptyList())) {
                        if (done.contains(l.id)) {
                            continue;
                        }
                        int z = l.lat.length - 1;
                        boolean back = node(l, 0) != node(tip[0], tip[1]);
                        int a = back ? z - 1 : 1;
                        double c = cos(prev, tip, l.lat[a], l.lon[a]);
                        if (next == null || c > best) {
                            next = l;
                            flip = back;
                            best = c;
                        }
                    }
                    if (next == null) {
                        break;
                    }
                    done.add(next.id);
                    int n = next.lat.length;
                    for (int i = 1; i < n; i++) {
                        int k = flip ? n - 1 - i : i;
                        int[] q = {next.lat[k], next.lon[k]};
                        if (side == 0) {
                            pts.addLast(q);
                        } else {
                            pts.addFirst(q);
                        }
                    }
                }
            }
            int[] lat = new int[pts.size()], lon = new int[pts.size()];
            int i = 0;
            for (int[] p : pts) {
                lat[i] = p[0];
                lon[i++] = p[1];
            }
            out.add(new EspRoads.Line(first.id, lat, lon));
        }
        return out;
    }

    private static int[] second(java.util.ArrayDeque<int[]> pts, int side) {
        java.util.Iterator<int[]> it = side == 0 ? pts.descendingIterator() : pts.iterator();
        it.next();
        return it.next();
    }

    private static double cos(int[] a, int[] b, int lat, int lon) {
        double k = Math.cos(Math.toRadians(b[0] * 1e-6));
        double ux = (b[1] - a[1]) * k, uy = b[0] - a[0], vx = (lon - b[1]) * k, vy = lat - b[0];
        double l = Math.hypot(ux, uy) * Math.hypot(vx, vy);
        return l == 0 ? -1 : (ux * vx + uy * vy) / l;
    }

    private static long node(EspRoads.Line l, int i) {
        return node(l.lat[i], l.lon[i]);
    }

    private static long node(int lat, int lon) {
        return (long) lat << 32 | (lon & 0xFFFFFFFFL);
    }

    static byte[] pos(int latE7, int lonE7, double headingDeg, double speedMs) {
        byte[] b = new byte[14];
        b[0] = OP_POS;
        i32(b, 1, latE7);
        i32(b, 5, lonE7);
        u16(b, 9, (int) (Math.rint((((headingDeg % 360) + 360) % 360) * 100) % 36000));
        u16(b, 11, (int) Math.min(65535, Math.rint(Math.max(0, speedMs) * 100)));
        return b;   // byte 13 = 0: firmware tu chon ty le theo toc do
    }

    static byte[] clear() {
        return new byte[]{OP_CLEAR};
    }

    static double distance(int latA, int lonA, int latB, int lonB) {
        double m = M_PER_DEG * 1e-7;
        return Math.hypot(((long) latA - latB) * m, ((long) lonA - lonB) * m * Math.cos(Math.toRadians(latA * 1e-7)));
    }

    /** Huong (do, 0 = Bac) cua doan tuyen gan vi tri nhat; NaN neu xe cach tuyen hon maxM. */
    static double routeHeading(int[] latE6, int[] lonE6, int latE7, int lonE7, double maxM) {
        double mLat = M_PER_DEG * 1e-7, mLon = mLat * Math.cos(Math.toRadians(latE7 * 1e-7));
        double best = maxM, heading = Double.NaN;
        for (int i = 0; i + 1 < latE6.length; i++) {
            double ax = (lonE6[i] * 10L - lonE7) * mLon, ay = (latE6[i] * 10L - latE7) * mLat;
            double dx = (lonE6[i + 1] - lonE6[i]) * 10L * mLon, dy = (latE6[i + 1] - latE6[i]) * 10L * mLat;
            double l2 = dx * dx + dy * dy;
            if (l2 < 1e-6) {
                continue;
            }
            double t = Math.max(0, Math.min(1, -(ax * dx + ay * dy) / l2));
            double d = Math.hypot(ax + t * dx, ay + t * dy);
            if (d < best) {
                best = d;
                heading = (Math.toDegrees(Math.atan2(dx, dy)) + 360) % 360;
            }
        }
        return heading;
    }

    static List<byte[]> polyPackets(int sid, int cls, List<int[]> pts, int maxLen) {
        List<byte[]> out = new ArrayList<>();
        int i = 0;
        while (i < pts.size() - 1) {
            ByteArrayOutputStream body = new ByteArrayOutputStream();
            body.write(OP_POLY);
            body.write(sid);
            body.write(cls);
            body.write(0);
            zz(pts.get(i)[0], body);
            zz(pts.get(i)[1], body);
            int j = i + 1;
            for (; j < pts.size(); j++) {
                ByteArrayOutputStream e = new ByteArrayOutputStream();
                zz(pts.get(j)[0] - pts.get(j - 1)[0], e);
                zz(pts.get(j)[1] - pts.get(j - 1)[1], e);
                if (body.size() + e.size() > maxLen) {
                    break;
                }
                body.write(e.toByteArray(), 0, e.size());
            }
            if (j == i + 1) {
                throw new IllegalArgumentException("goi qua nho cho 2 diem");
            }
            out.add(body.toByteArray());
            i = j - 1;
        }
        return out;
    }

    private static void zz(int v, ByteArrayOutputStream out) {
        int u = (v << 1) ^ (v >> 31);
        while ((u & ~0x7F) != 0) {
            out.write((u & 0x7F) | 0x80);
            u >>>= 7;
        }
        out.write(u);
    }

    static List<int[]> round(List<double[]> pts) {
        List<int[]> out = new ArrayList<>(pts.size());
        for (double[] p : pts) {
            int x = (int) Math.rint(p[0]), y = (int) Math.rint(p[1]);
            int[] last = out.isEmpty() ? null : out.get(out.size() - 1);
            if (last == null || last[0] != x || last[1] != y) {
                out.add(new int[]{x, y});
            }
        }
        return out;
    }

    /** Cat polyline theo hinh tron tam (0,0). */
    static List<List<double[]>> clipCircle(List<double[]> pts, double r) {
        List<List<double[]>> out = new ArrayList<>();
        List<double[]> cur = new ArrayList<>();
        for (int i = 0; i + 1 < pts.size(); i++) {
            double ax = pts.get(i)[0], ay = pts.get(i)[1];
            double dx = pts.get(i + 1)[0] - ax, dy = pts.get(i + 1)[1] - ay;
            double a = dx * dx + dy * dy, b = 2 * (ax * dx + ay * dy), c = ax * ax + ay * ay - r * r;
            if (a < 1e-12) {
                continue;
            }
            double disc = b * b - 4 * a * c;
            double s = 1, e = 0;
            if (disc > 0) {
                double q = Math.sqrt(disc);
                s = Math.max(0, (-b - q) / (2 * a));
                e = Math.min(1, (-b + q) / (2 * a));
            }
            if (s >= e) {
                cur = flush(out, cur);
                continue;
            }
            if (s > 0 || cur.isEmpty()) {
                cur = flush(out, cur);
                cur.add(new double[]{ax + s * dx, ay + s * dy});
            }
            cur.add(new double[]{ax + e * dx, ay + e * dy});
            if (e < 1) {
                cur = flush(out, cur);
            }
        }
        flush(out, cur);
        return out;
    }

    private static List<double[]> flush(List<List<double[]>> out, List<double[]> cur) {
        if (cur.size() >= 2) {
            out.add(cur);
        }
        return new ArrayList<>();
    }

    /** Douglas-Peucker. */
    static List<double[]> simplify(List<double[]> pts, double tol) {
        int n = pts.size();
        if (n <= 2) {
            return pts;
        }
        boolean[] keep = new boolean[n];
        keep[0] = keep[n - 1] = true;
        ArrayList<int[]> stack = new ArrayList<>();
        stack.add(new int[]{0, n - 1});
        while (!stack.isEmpty()) {
            int[] s = stack.remove(stack.size() - 1);
            double worst = tol;
            int at = -1;
            for (int k = s[0] + 1; k < s[1]; k++) {
                double d = segDist(pts.get(k), pts.get(s[0]), pts.get(s[1]));
                if (d > worst) {
                    worst = d;
                    at = k;
                }
            }
            if (at >= 0) {
                keep[at] = true;
                stack.add(new int[]{s[0], at});
                stack.add(new int[]{at, s[1]});
            }
        }
        List<double[]> out = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            if (keep[i]) {
                out.add(pts.get(i));
            }
        }
        return out;
    }

    private static double segDist(double[] p, double[] a, double[] b) {
        double dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy;
        double t = l2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2));
        return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    }

    private static void u16(byte[] b, int o, int v) {
        b[o] = (byte) v;
        b[o + 1] = (byte) (v >> 8);
    }

    private static void i32(byte[] b, int o, int v) {
        u16(b, o, v);
        u16(b, o + 2, v >> 16);
    }
}

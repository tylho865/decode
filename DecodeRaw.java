// DecodeRaw.java - decode sensor .cbor captures to measured values only.
//
// No verdicts, no estimates, no inferred quantities: every number printed is
// computed directly from the capture's samples. Zero dependencies, Java 11+.
//
// Run:  java DecodeRaw.java capture.cbor [more.cbor ...]
//   -q      summary lines only (no per-stream detail)
//   --csv   also write <name>_imu.csv / _tmp.csv / _mag.csv / _mic.wav, plus
//           <name>_temps.csv - one combined table of both temperature sources:
//             time_s,tmp_C,imu_temp_C
//           One row per tmp sample. Both columns hold real measured values, no
//           interpolation: the imu stream runs at 400 Hz and the tmp slots on a
//           16 Hz grid, and 400/16 = 25, so every tmp timestamp lands exactly on
//           an imu sample. (6-channel captures have no imu temp, so that column
//           is omitted.)
//
// Wire format (measured on this device):
//   imu  int16 LE x6 or x7 @ 400 Hz = milli-(m/s^2) accel, milli-(rad/s) gyro,
//        and (in 7-channel captures) a 7th channel: IMU die / board temperature
//        in milli-degrees C. NOTE: milli-C overflows int16 above 32.767 C, so
//        hot readings wrap negative; this tool unwraps them as uint16, giving a
//        usable range of 0.000-65.535 C. Genuine sub-zero board temps would be
//        indistinguishable from that upper range - flagged when unwrap occurs.
//        Channel count is auto-detected per file.
//   tmp  int64 LE x1 @ 16 Hz   = integer MICRO-degrees C; zero slots = no sample
//   mag  int16 LE x3 @ 100 Hz  = 0.1 uT per LSB
//   mic  int16 LE x1 @ 16 kHz  = PCM s16le

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.security.MessageDigest;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

public class DecodeRaw {

    static final double IMU_HZ = 400.0;              // imu stream sample rate
    static final double TMP_SLOT_HZ = 16.0;          // tmp buffer slot rate
    static final int IMU_PER_TMP_SLOT = (int)(IMU_HZ / TMP_SLOT_HZ);   // 25, exact

    public static void main(String[] args) throws Exception {
        boolean quiet = false, csv = false;
        java.util.List<String> files = new java.util.ArrayList<>();
        for (String a : args) {
            if (a.equals("-q")) quiet = true;
            else if (a.equals("--csv")) csv = true;
            else if (a.equals("-h") || a.equals("--help")) {
                System.out.println("usage: java DecodeRaw.java [-q] [--csv] capture.cbor [more ...]");
                return;
            } else files.add(a);
        }
        if (files.isEmpty()) {
            System.out.println("usage: java DecodeRaw.java [-q] [--csv] capture.cbor [more ...]");
            return;
        }
        if (quiet) System.out.printf(Locale.US, "%-30s %8s %8s %8s %8s %8s %8s %8s %8s %8s%n",
                "file", "tmpC", "dT/5s", "boardC", "grav", "vib", "spinMax", "micRMS", "roar", "hiss");
        for (String f : files) {
            try { process(Paths.get(f), quiet, csv); }
            catch (Exception e) { System.out.println(f + ": FAILED - " + e.getMessage()); }
        }
    }

    static void process(Path path, boolean quiet, boolean csv) throws Exception {
        byte[] raw = Files.readAllBytes(path);
        Map<String, byte[]> s = new Cbor(raw).topMap();
        String stem = path.getFileName().toString().replaceAll("\\.cbor$", "");
        Path dir = (path.getParent() == null) ? Paths.get(".") : path.getParent();

        // ---- IMU: accel magnitude, its std, per-axis gyro std, board temp ----
        short[] imu = asI16(s.get("imu"));
        int nch = detectChannels(imu);
        int ns = imu.length / nch;
        double[] amag = new double[ns];
        double[][] gyr = new double[3][ns];
        double[] board = (nch >= 7) ? new double[ns] : null;
        boolean wrapped = false;
        for (int k = 0; k < ns; k++) {
            double ax = imu[nch*k]*1e-3, ay = imu[nch*k+1]*1e-3, az = imu[nch*k+2]*1e-3;
            amag[k] = Math.sqrt(ax*ax + ay*ay + az*az);
            for (int c = 0; c < 3; c++) gyr[c][k] = imu[nch*k+3+c];   // counts == mrad/s
            if (board != null) {
                int v = imu[nch*k+6];
                if (v < 0) { v += 65536; wrapped = true; }   // int16 milli-C overflow
                board[k] = v / 1000.0;
            }
        }
        double grav = mean(amag), vib = std(amag) * 1000.0;
        double[] gStd = { std(gyr[0]), std(gyr[1]), std(gyr[2]) };
        double spinMax = Math.max(gStd[0], Math.max(gStd[1], gStd[2]));
        double[] accMean = new double[3];
        for (int k = 0; k < ns; k++) for (int c = 0; c < 3; c++) accMean[c] += imu[nch*k+c]*1e-3/ns;

        // ---- MAG ----
        short[] mag = asI16(s.get("mag"));
        double[] mMean = new double[3];
        int nm = mag.length / 3;
        for (int k = 0; k < nm; k++) for (int c = 0; c < 3; c++) mMean[c] += mag[3*k+c]*0.1/nm;
        double B = Math.sqrt(mMean[0]*mMean[0] + mMean[1]*mMean[1] + mMean[2]*mMean[2]);

        // ---- TMP (zero slots skipped: they mean "no new sample") ----
        long[] t = asI64(s.get("tmp"));
        int tn = 0; double tsum = 0, tMin = Double.MAX_VALUE, tMax = -Double.MAX_VALUE, tFirst = 0, tLast = 0;
        for (long v : t) {
            if (v == 0) continue;
            double c = v / 1e6;
            if (tn == 0) tFirst = c;
            tLast = c; tsum += c; tn++;
            tMin = Math.min(tMin, c); tMax = Math.max(tMax, c);
        }
        double tMean = tn > 0 ? tsum / tn : Double.NaN;
        double tTrend = tn > 0 ? tLast - tFirst : Double.NaN;

        // ---- MIC ----
        short[] mic = asI16(s.get("mic"));
        double mm = 0;
        for (short v : mic) mm += v;
        mm /= mic.length;
        double ss = 0, peak = 0;
        for (short v : mic) { double d = v - mm; ss += d*d; peak = Math.max(peak, Math.abs(d)); }
        double micRms = Math.sqrt(ss / mic.length);
        double roar = bandDb(mic, mm, 20, 80);
        double hiss = bandDb(mic, mm, 2000, 6000);

        if (quiet) {
            System.out.printf(Locale.US, "%-30s %8.2f %8.2f %8s %8.2f %8.0f %8.1f %8.0f %8.1f %8.1f%n",
                    path.getFileName(), tMean, tTrend,
                    board != null ? String.format(Locale.US, "%.2f", mean(board)) : "-",
                    grav, vib, spinMax, micRms, roar, hiss);
        } else {
            System.out.println("== " + path.getFileName() + "  (sha256 " + sha16(raw) + ", " + raw.length + " bytes) ==");
            System.out.printf(Locale.US, "tmp  : %d samples  mean %.3f C (%.1f F)  min %.3f  max %.3f  first->last %+.3f C%n",
                    tn, tMean, tMean*9/5+32, tMin, tMax, tTrend);
            if (board != null)
                System.out.printf(Locale.US, "board: %d samples  mean %.3f C (%.1f F)  min %.3f  max %.3f  first->last %+.3f C%s%n",
                        ns, mean(board), mean(board)*9/5+32, min(board), max(board),
                        board[ns-1]-board[0],
                        wrapped ? "   [int16 milli-C overflow unwrapped as uint16]" : "");
            if (tn > 0 && board != null)
                System.out.printf(Locale.US, "diff : tmp - board = %+.3f C%n", tMean - mean(board));
            System.out.printf(Locale.US, "imu  : %d channels  |acc| mean %.3f m/s^2  |acc| std %.1f mm/s^2  gyro std/axis [%.1f %.1f %.1f] mrad/s%n",
                    nch, grav, vib, gStd[0], gStd[1], gStd[2]);
            System.out.printf(Locale.US, "       acc mean [%.2f %.2f %.2f] m/s^2  (%d samples)%n",
                    accMean[0], accMean[1], accMean[2], ns);
            System.out.printf(Locale.US, "mag  : mean [%.1f %.1f %.1f] uT  |B| %.1f uT  (%d samples)%n",
                    mMean[0], mMean[1], mMean[2], B, nm);
            System.out.printf(Locale.US, "mic  : RMS %.0f counts  peak %.0f  band 20-80Hz %.1f dB  band 2-6kHz %.1f dB  (%d samples)%n",
                    micRms, peak, roar, hiss, mic.length);
            System.out.println();
        }

        if (csv) {
            StringBuilder b = new StringBuilder("time_s,accX_ms2,accY_ms2,accZ_ms2,gyroX_rads,gyroY_rads,gyroZ_rads"
                    + (board != null ? ",boardTemp_C" : "") + "\n");
            for (int k = 0; k < ns; k++) {
                b.append(String.format(Locale.US, "%.6f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g", k/IMU_HZ,
                        imu[nch*k]*1e-3, imu[nch*k+1]*1e-3, imu[nch*k+2]*1e-3,
                        imu[nch*k+3]*1e-3, imu[nch*k+4]*1e-3, imu[nch*k+5]*1e-3));
                if (board != null) b.append(String.format(Locale.US, ",%.6g", board[k]));
                b.append(System.lineSeparator());
            }
            Files.writeString(dir.resolve(stem + "_imu.csv"), b.toString());

            b = new StringBuilder("time_s,magX_uT,magY_uT,magZ_uT\n");
            for (int k = 0; k < nm; k++)
                b.append(String.format(Locale.US, "%.6f,%.6g,%.6g,%.6g%n", k/100.0,
                        mag[3*k]*0.1, mag[3*k+1]*0.1, mag[3*k+2]*0.1));
            Files.writeString(dir.resolve(stem + "_mag.csv"), b.toString());

            b = new StringBuilder("time_s,temp_C\n");
            for (int k = 0; k < t.length; k++)
                if (t[k] != 0) b.append(String.format(Locale.US, "%.6f,%.6g%n", k/TMP_SLOT_HZ, t[k]/1e6));
            Files.writeString(dir.resolve(stem + "_tmp.csv"), b.toString());

            // ---- combined temperature table: one row per tmp sample ----
            // TMP_SLOT_HZ and IMU_HZ divide evenly (400/16 = 25), so each tmp
            // timestamp maps to imu sample index k * IMU_PER_TMP_SLOT exactly.
            b = new StringBuilder("time_s,tmp_C" + (board != null ? ",imu_temp_C" : "") + "\n");
            for (int k = 0; k < t.length; k++) {
                if (t[k] == 0) continue;
                double time = k / TMP_SLOT_HZ;
                b.append(String.format(Locale.US, "%.6f,%.4f", time, t[k] / 1e6));
                if (board != null) {
                    int idx = k * IMU_PER_TMP_SLOT;
                    if (idx < ns) b.append(String.format(Locale.US, ",%.4f", board[idx]));
                    else          b.append(",");        // tmp slot past end of imu stream
                }
                b.append(System.lineSeparator());
            }
            Files.writeString(dir.resolve(stem + "_temps.csv"), b.toString());

            writeWav(dir.resolve(stem + "_mic.wav"), mic, 16000);
        }
    }

    // ---- CBOR (top-level map of text key -> byte string) ------------------
    static final class Cbor {
        final byte[] b; int i = 0;
        Cbor(byte[] b) { this.b = b; }
        int u8() { return b[i++] & 0xFF; }
        long uarg(int info) {
            if (info < 24) return info;
            int n = (info == 24) ? 1 : (info == 25) ? 2 : (info == 26) ? 4 : (info == 27) ? 8 : -1;
            if (n < 0) throw new RuntimeException("bad CBOR additional-info");
            long v = 0;
            for (int k = 0; k < n; k++) v = (v << 8) | u8();
            return v;
        }
        Map<String, byte[]> topMap() {
            int ib = u8();
            if ((ib >> 5) != 5) throw new RuntimeException("not a CBOR map (JSON manifest?)");
            long cnt = uarg(ib & 0x1F);
            Map<String, byte[]> out = new LinkedHashMap<>();
            for (long k = 0; k < cnt; k++) {
                int kb = u8();
                int klen = (int) uarg(kb & 0x1F);
                String key = new String(b, i, klen, StandardCharsets.UTF_8); i += klen;
                int vb = u8();
                int vlen = (int) uarg(vb & 0x1F);
                byte[] val = new byte[vlen];
                System.arraycopy(b, i, val, 0, vlen); i += vlen;
                out.put(key, val);
            }
            return out;
        }
    }

    static short[] asI16(byte[] buf) {
        short[] v = new short[buf.length / 2];
        ByteBuffer.wrap(buf).order(ByteOrder.LITTLE_ENDIAN).asShortBuffer().get(v);
        return v;
    }
    static long[] asI64(byte[] buf) {
        long[] v = new long[buf.length / 8];
        ByteBuffer.wrap(buf).order(ByteOrder.LITTLE_ENDIAN).asLongBuffer().get(v);
        return v;
    }
    /** IMU stream is 6-channel (older firmware) or 7-channel (adds board temp).
     *  Decided by exact divisibility; if both fit, by which gives ~9.81 m/s^2. */
    static int detectChannels(short[] imu) {
        java.util.List<Integer> cands = new java.util.ArrayList<>();
        for (int c : new int[]{7, 6}) if (imu.length % c == 0) cands.add(c);
        if (cands.isEmpty())
            throw new RuntimeException("imu length " + imu.length + " not divisible by 6 or 7");
        if (cands.size() == 1) return cands.get(0);
        int best = cands.get(0); double bestErr = Double.MAX_VALUE;
        for (int c : cands) {
            int n = imu.length / c, sum0 = 0; double sum = 0;
            for (int k = 0; k < n; k++) {
                double ax = imu[c*k]*1e-3, ay = imu[c*k+1]*1e-3, az = imu[c*k+2]*1e-3;
                sum += Math.sqrt(ax*ax + ay*ay + az*az);
            }
            double err = Math.abs(sum/n - 9.81);
            if (err < bestErr) { bestErr = err; best = c; }
        }
        return best;
    }

    static double min(double[] a) { double m = a[0]; for (double v : a) m = Math.min(m, v); return m; }
    static double max(double[] a) { double m = a[0]; for (double v : a) m = Math.max(m, v); return m; }

    static double mean(double[] a) { double m = 0; for (double v : a) m += v; return m / a.length; }
    static double std(double[] a) {
        double m = mean(a), s = 0;
        for (double v : a) s += (v - m) * (v - m);
        return Math.sqrt(s / a.length);
    }

    static double bandDb(short[] x, double mean, double lo, double hi) {
        int n = x.length, m = Integer.highestOneBit(n);
        if (m < n) m <<= 1;
        double[] re = new double[m], im = new double[m];
        for (int k = 0; k < n; k++) {
            double w = 0.5 * (1 - Math.cos(2 * Math.PI * k / (n - 1)));
            re[k] = (x[k] - mean) * w;
        }
        fft(re, im);
        double binw = 16000.0 / m, sum = 0;
        for (int k = (int)(lo/binw); k < (int)(hi/binw) && k <= m/2; k++) sum += re[k]*re[k] + im[k]*im[k];
        return 10 * Math.log10(sum + 1e-9) - 10 * Math.log10((double) m / n);
    }

    static void fft(double[] re, double[] im) {
        int n = re.length;
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1) j ^= bit;
            j |= bit;
            if (i < j) { double tr=re[i]; re[i]=re[j]; re[j]=tr; double ti=im[i]; im[i]=im[j]; im[j]=ti; }
        }
        for (int len = 2; len <= n; len <<= 1) {
            double ang = -2 * Math.PI / len, wr = Math.cos(ang), wi = Math.sin(ang);
            for (int i = 0; i < n; i += len) {
                double cr = 1, ci = 0;
                for (int k = 0; k < len/2; k++) {
                    int a = i+k, b = i+k+len/2;
                    double xr = re[b]*cr - im[b]*ci, xi = re[b]*ci + im[b]*cr;
                    re[b] = re[a]-xr; im[b] = im[a]-xi;
                    re[a] += xr;      im[a] += xi;
                    double ncr = cr*wr - ci*wi;
                    ci = cr*wi + ci*wr; cr = ncr;
                }
            }
        }
    }

    static void writeWav(Path out, short[] pcm, int fs) throws IOException {
        ByteBuffer bb = ByteBuffer.allocate(44 + pcm.length*2).order(ByteOrder.LITTLE_ENDIAN);
        bb.put("RIFF".getBytes()).putInt(36 + pcm.length*2).put("WAVE".getBytes());
        bb.put("fmt ".getBytes()).putInt(16).putShort((short)1).putShort((short)1)
          .putInt(fs).putInt(fs*2).putShort((short)2).putShort((short)16);
        bb.put("data".getBytes()).putInt(pcm.length*2);
        for (short v : pcm) bb.putShort(v);
        Files.write(out, bb.array());
    }

    static String sha16(byte[] b) throws Exception {
        byte[] h = MessageDigest.getInstance("SHA-256").digest(b);
        StringBuilder sb = new StringBuilder();
        for (int k = 0; k < 8; k++) sb.append(String.format("%02x", h[k]));
        return sb.toString();
    }
}

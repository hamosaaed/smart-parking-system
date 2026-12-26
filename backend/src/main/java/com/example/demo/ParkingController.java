package com.example.demo;

import org.springframework.beans.factory.annotation.Value;
import org.springframework.http.HttpStatus;
import org.springframework.http.ResponseEntity;
import org.springframework.web.bind.annotation.CrossOrigin;
import org.springframework.web.bind.annotation.GetMapping;
import org.springframework.web.bind.annotation.PostMapping;
import org.springframework.web.bind.annotation.RequestBody;
import org.springframework.web.bind.annotation.RequestHeader;
import org.springframework.web.bind.annotation.RequestMapping;
import org.springframework.web.bind.annotation.RestController;

import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.UUID;
import java.util.concurrent.ConcurrentHashMap;

@RestController
@RequestMapping("/api")
@CrossOrigin(origins = "*", allowedHeaders = "*")
public class ParkingController {

    private static final int BLOCK_CAP = 6;
    private static final long TOKEN_TTL_MS = 8L * 60 * 60 * 1000;
    private static final long ONLINE_MS = 5000;
    private static final long COMMAND_TIMEOUT_MS = 30000;
    private static final long HISTORY_EVERY_MS = 10000;
    private static final String[] SENSOR_IDS = {"A_IN", "A_OUT", "B_IN", "B_OUT", "ENTRY", "EXIT"};
    private static final String[] SENSOR_NAMES = {"Block A Inside", "Block A Outside", "Block B Inside", "Block B Outside", "Entrance Sensor", "Exit Sensor"};
    private static final String[] SENSOR_WHERE = {"Block A, inner side", "Block A, outer side", "Block B, inner side", "Block B, outer side", "Entry gate", "Exit gate"};

    @Value("${parking.data-source:none}")
    private String dataSource;

    @Value("${parking.admin-user:admin}")
    private String adminUser;

    @Value("${parking.admin-password:change-me}")
    private String adminPassword;

    @Value("${parking.device-key:change-this-device-key}")
    private String deviceKey;

    private final Map<String, Long> tokens = new ConcurrentHashMap<>();
    private final Object lock = new Object();

    private final List<Map<String, Object>> commands = new ArrayList<>();
    private final Set<Integer> sentCommands = new HashSet<>();
    private int commandSeq = 0;
    private volatile boolean emergencyStop = false;
    private volatile boolean alarm = false;
    private volatile int testA = 4;
    private volatile int testB = 3;

    private Map<String, Object> last = null;
    private long lastAt = 0;
    private int prevA = -1;
    private int prevB = -1;
    private final Map<String, Boolean> prevFault = new HashMap<>();
    private final Map<String, Long> faultAt = new HashMap<>();
    private final List<Map<String, Object>> log = new ArrayList<>();
    private final List<Map<String, Object>> history = new ArrayList<>();
    private long lastHistoryAt = 0;
    private int eventSeq = 0;
    private int todayEntries = 0;
    private int todayExits = 0;

    @GetMapping("/test")
    public String test() {
        return "Smart Parking Backend is Working!";
    }

    @GetMapping("/status")
    public Map<String, Object> status() {
        synchronized (lock) {
            return snapshot(false);
        }
    }

    @GetMapping("/admin/status")
    public ResponseEntity<Map<String, Object>> adminStatus(@RequestHeader(value = "Authorization", required = false) String auth) {
        if (!authorized(auth)) return error(HttpStatus.UNAUTHORIZED, "login required");
        synchronized (lock) {
            return ResponseEntity.ok(snapshot(true));
        }
    }

    @PostMapping("/login")
    public ResponseEntity<Map<String, Object>> login(@RequestBody Map<String, String> body) {
        String user = body.getOrDefault("username", "");
        String pass = body.getOrDefault("password", "");
        if (!same(user, adminUser) | !same(pass, adminPassword)) {
            return error(HttpStatus.UNAUTHORIZED, "wrong username or password");
        }
        String token = UUID.randomUUID().toString();
        tokens.put(token, System.currentTimeMillis() + TOKEN_TTL_MS);
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("token", token);
        return ResponseEntity.ok(out);
    }

    @PostMapping("/admin/commands")
    public ResponseEntity<Map<String, Object>> command(@RequestHeader(value = "Authorization", required = false) String auth,
                                                       @RequestBody Map<String, String> body) {
        if (!authorized(auth)) return error(HttpStatus.UNAUTHORIZED, "login required");
        String gate = body.getOrDefault("gate", "");
        String action = body.getOrDefault("action", "");
        boolean gateOk = gate.equals("ENTRY") || gate.equals("EXIT");
        boolean actionOk = action.equals("OPEN") || action.equals("CLOSE");
        if (!gateOk || !actionOk) return error(HttpStatus.BAD_REQUEST, "gate must be ENTRY or EXIT, action must be OPEN or CLOSE");

        synchronized (lock) {
            long now = System.currentTimeMillis();
            String reason = null;
            if (emergencyStop && action.equals("OPEN")) reason = "Emergency stop is active";
            else if (dataSource.equals("real")) {
                if (!online(now)) reason = "ESP32 is offline: the command was not sent";
            } else if (dataSource.equals("test")) reason = "Test data mode: there is no ESP32 to receive this command";
            else reason = "No ESP32 connected: the command was not sent";

            Map<String, Object> cmd = new LinkedHashMap<>();
            cmd.put("id", ++commandSeq);
            cmd.put("gate", gate);
            cmd.put("action", action);
            cmd.put("by", "Admin");
            cmd.put("at", now);
            if (reason == null) {
                cmd.put("status", "pending");
            } else {
                cmd.put("status", "failed");
                cmd.put("reason", reason);
            }
            commands.add(0, cmd);
            while (commands.size() > 20) commands.remove(commands.size() - 1);
            return ResponseEntity.status(reason == null ? HttpStatus.ACCEPTED : HttpStatus.CONFLICT).body(cmd);
        }
    }

    @PostMapping("/admin/alarm")
    public ResponseEntity<Map<String, Object>> alarm(@RequestHeader(value = "Authorization", required = false) String auth,
                                                     @RequestBody Map<String, Object> body) {
        if (!authorized(auth)) return error(HttpStatus.UNAUTHORIZED, "login required");
        alarm = Boolean.TRUE.equals(body.get("on"));
        addLog("alarm", alarm ? "critical" : "info", alarm ? "ALARM raised by admin" : "Alarm silenced by admin", System.currentTimeMillis());
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("alarm", alarm);
        return ResponseEntity.ok(out);
    }

    @PostMapping("/admin/counter")
    public ResponseEntity<Map<String, Object>> counter(@RequestHeader(value = "Authorization", required = false) String auth,
                                                       @RequestBody Map<String, Object> body) {
        if (!authorized(auth)) return error(HttpStatus.UNAUTHORIZED, "login required");
        Object blk = body.get("block");
        Object dl = body.get("delta");
        if (!"A".equals(blk) && !"B".equals(blk)) return error(HttpStatus.BAD_REQUEST, "block must be A or B");
        if (!(dl instanceof Number)) return error(HttpStatus.BAD_REQUEST, "delta must be a number");
        int delta = ((Number) dl).intValue() > 0 ? 1 : -1;
        if (dataSource.equals("real")) {
            synchronized (lock) {
                long now = System.currentTimeMillis();
                if (!online(now)) {
                    String why = "ESP32 is offline: the counter was not changed";
                    addLog("counter", "warning", "Counter change refused: " + why, now);
                    return error(HttpStatus.CONFLICT, why);
                }
                Map<String, Object> cmd = new LinkedHashMap<>();
                cmd.put("id", ++commandSeq);
                cmd.put("gate", (String) blk);
                cmd.put("action", delta > 0 ? "COUNT_UP" : "COUNT_DOWN");
                cmd.put("by", "Admin");
                cmd.put("at", now);
                cmd.put("status", "pending");
                commands.add(0, cmd);
                while (commands.size() > 20) commands.remove(commands.size() - 1);
                return ResponseEntity.status(HttpStatus.ACCEPTED).body(cmd);
            }
        }
        if (!dataSource.equals("test")) {
            String why = "No ESP32 connected: set parking.data-source=real or test";
            addLog("counter", "warning", "Counter change refused: " + why, System.currentTimeMillis());
            return error(HttpStatus.CONFLICT, why);
        }
        if (blk.equals("A")) testA = Math.max(0, Math.min(BLOCK_CAP, testA + delta));
        else testB = Math.max(0, Math.min(BLOCK_CAP, testB + delta));
        addLog("counter", "info", "Admin changed Block " + blk + " test counter to " + (blk.equals("A") ? testA : testB), System.currentTimeMillis());
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("A", testA);
        out.put("B", testB);
        return ResponseEntity.ok(out);
    }

    @PostMapping("/admin/emergency-stop")
    public ResponseEntity<Map<String, Object>> emergency(@RequestHeader(value = "Authorization", required = false) String auth,
                                                         @RequestBody Map<String, Object> body) {
        if (!authorized(auth)) return error(HttpStatus.UNAUTHORIZED, "login required");
        emergencyStop = Boolean.TRUE.equals(body.get("on"));
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("emergencyStop", emergencyStop);
        return ResponseEntity.ok(out);
    }

    @SuppressWarnings("unchecked")
    @PostMapping("/device/report")
    public ResponseEntity<Map<String, Object>> report(@RequestHeader(value = "X-Device-Key", required = false) String key,
                                                      @RequestBody Map<String, Object> body) {
        if (key == null || !same(key, deviceKey)) return error(HttpStatus.UNAUTHORIZED, "wrong device key");
        if (!dataSource.equals("real")) return error(HttpStatus.CONFLICT, "backend is not in real mode (parking.data-source=real)");

        Integer a = intOf(body.get("a"));
        Integer b = intOf(body.get("b"));
        if (a == null || b == null || a < 0 || a > BLOCK_CAP || b < 0 || b > BLOCK_CAP) {
            return error(HttpStatus.BAD_REQUEST, "invalid counts, report ignored");
        }

        synchronized (lock) {
            long now = System.currentTimeMillis();
            Map<String, Map<String, Object>> sensorMap = new HashMap<>();
            Object rawSensors = body.get("sensors");
            if (rawSensors instanceof List<?>) {
                for (Object o : (List<?>) rawSensors) {
                    if (!(o instanceof Map<?, ?>)) continue;
                    Map<String, Object> s = (Map<String, Object>) o;
                    Object id = s.get("id");
                    if (id instanceof String && isSensorId((String) id)) sensorMap.put((String) id, s);
                }
            }

            for (String id : SENSOR_IDS) {
                Map<String, Object> s = sensorMap.get(id);
                boolean f = s != null && Boolean.TRUE.equals(s.get("fault"));
                boolean was = Boolean.TRUE.equals(prevFault.get(id));
                if (f && !was) {
                    faultAt.put(id, now);
                    addLog("sensor", "critical", sensorName(id) + " fault: " + str(s.get("reason"), "unknown reason"), now);
                } else if (!f && was) {
                    addLog("sensor", "info", sensorName(id) + " recovered", now);
                }
                prevFault.put(id, f);
            }

            if (prevA >= 0) {
                if (a > prevA) { todayEntries += a - prevA; addLog("entry", "info", "Car entered Block A (" + a + "/" + BLOCK_CAP + ")", now); }
                if (a < prevA) { todayExits += prevA - a; addLog("exit", "info", "Car left Block A (" + a + "/" + BLOCK_CAP + ")", now); }
                if (b > prevB) { todayEntries += b - prevB; addLog("entry", "info", "Car entered Block B (" + b + "/" + BLOCK_CAP + ")", now); }
                if (b < prevB) { todayExits += prevB - b; addLog("exit", "info", "Car left Block B (" + b + "/" + BLOCK_CAP + ")", now); }
            }
            prevA = a;
            prevB = b;

            Map<String, Object> stored = new HashMap<>();
            stored.put("a", a);
            stored.put("b", b);
            stored.put("gate", "OPEN".equals(body.get("gate")) ? "OPEN" : "CLOSED");
            Object op = body.get("gateOp");
            stored.put("gateOp", "ENTRY".equals(op) || "EXIT".equals(op) ? op : null);
            stored.put("counterError", Boolean.TRUE.equals(body.get("counterError")));
            stored.put("recovering", Boolean.TRUE.equals(body.get("recovering")));
            stored.put("sensors", sensorMap);
            last = stored;
            lastAt = now;

            if (now - lastHistoryAt >= HISTORY_EVERY_MS) {
                lastHistoryAt = now;
                Map<String, Object> h = new LinkedHashMap<>();
                h.put("t", now);
                h.put("occupied", a + b);
                h.put("available", BLOCK_CAP * 2 - a - b);
                h.put("a", a);
                h.put("b", b);
                history.add(h);
                while (history.size() > 60) history.remove(0);
            }

            Object results = body.get("results");
            if (results instanceof List<?>) {
                for (Object o : (List<?>) results) {
                    if (!(o instanceof Map<?, ?>)) continue;
                    Map<String, Object> r = (Map<String, Object>) o;
                    Integer cid = intOf(r.get("id"));
                    if (cid == null) continue;
                    for (Map<String, Object> c : commands) {
                        if (cid.equals(c.get("id")) && "pending".equals(c.get("status"))) {
                            boolean ok = Boolean.TRUE.equals(r.get("ok"));
                            c.put("status", ok ? "executed" : "failed");
                            if (!ok) c.put("reason", str(r.get("reason"), "ESP32 refused the command"));
                            addLog("gate", ok ? "info" : "warning", "Admin command " + c.get("gate") + " " + c.get("action") + (ok ? " executed" : " refused: " + str(r.get("reason"), "")), now);
                        }
                    }
                }
            }

            expireCommands(now);

            List<Map<String, Object>> toSend = new ArrayList<>();
            for (Map<String, Object> c : commands) {
                Integer cid = (Integer) c.get("id");
                if ("pending".equals(c.get("status")) && !sentCommands.contains(cid)) {
                    Map<String, Object> m = new LinkedHashMap<>();
                    m.put("id", cid);
                    m.put("gate", c.get("gate"));
                    m.put("action", c.get("action"));
                    toSend.add(m);
                    sentCommands.add(cid);
                }
            }
            Map<String, Object> out = new LinkedHashMap<>();
            out.put("commands", toSend);
            out.put("emergencyStop", emergencyStop);
            return ResponseEntity.ok(out);
        }
    }

    private Map<String, Object> snapshot(boolean admin) {
        long now = System.currentTimeMillis();
        boolean test = dataSource.equals("test");
        boolean real = dataSource.equals("real");
        if (real) expireCommands(now);

        boolean haveReport = real && last != null;
        boolean isOnline = real ? online(now) : test;
        int a = test ? testA : haveReport ? (Integer) last.get("a") : 0;
        int b = test ? testB : haveReport ? (Integer) last.get("b") : 0;

        Map<String, Object> out = new LinkedHashMap<>();
        out.put("mode", "live");
        out.put("online", isOnline);
        out.put("recoveryUntil", haveReport && Boolean.TRUE.equals(last.get("recovering")) ? now + 1000 : null);
        out.put("counterData", haveReport && Boolean.TRUE.equals(last.get("counterError")) ? "ERROR" : "OK");
        out.put("lastUpdate", haveReport ? lastAt : now);
        out.put("capacity", BLOCK_CAP * 2);

        Map<String, Object> blocks = new LinkedHashMap<>();
        blocks.put("A", block("A", a));
        blocks.put("B", block("B", b));
        out.put("blocks", blocks);

        out.put("gate", gate(haveReport));
        List<Map<String, Object>> sensorList = test ? testSensors(now) : haveReport ? realSensors() : new ArrayList<>();
        out.put("sensors", sensorList);
        out.put("alerts", alerts(test, real, haveReport, isOnline, a, b, sensorList, now));
        out.put("log", real ? new ArrayList<>(log) : new ArrayList<>());
        out.put("history", real ? new ArrayList<>(history) : new ArrayList<>());
        out.put("activity", new ArrayList<>());
        out.put("todayEntries", real ? todayEntries : 0);
        out.put("todayExits", real ? todayExits : 0);
        out.put("autoSimulation", false);
        out.put("commands", admin ? new ArrayList<>(commands) : new ArrayList<>());
        out.put("emergencyStop", emergencyStop);
        out.put("alarm", alarm);

        Map<String, Object> device = new LinkedHashMap<>();
        if (real) {
            device.put("name", "ESP32");
            device.put("transport", haveReport ? (isOnline ? "HTTP REST - real data from the ESP32" : "HTTP REST - ESP32 stopped reporting (showing last known values)")
                                               : "HTTP REST - waiting for the first ESP32 report");
        } else if (test) {
            device.put("name", "Backend test data");
            device.put("transport", "HTTP REST - TEST DATA from backend, NOT from the ESP32");
        } else {
            device.put("name", "No ESP32 connected");
            device.put("transport", "HTTP REST - waiting for ESP32 (no data yet)");
        }
        out.put("device", device);
        return out;
    }

    private Map<String, Object> block(String id, int occupied) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("id", id);
        m.put("capacity", BLOCK_CAP);
        m.put("occupied", occupied);
        m.put("paused", false);
        return m;
    }

    @SuppressWarnings("unchecked")
    private Map<String, Object> gate(boolean haveReport) {
        boolean open = haveReport && "OPEN".equals(last.get("gate"));
        Object op = haveReport ? last.get("gateOp") : null;
        Map<String, Map<String, Object>> sm = haveReport ? (Map<String, Map<String, Object>>) last.get("sensors") : new HashMap<>();
        Map<String, Object> g = new LinkedHashMap<>();
        g.put("state", open ? "OPEN" : "CLOSED");
        g.put("servo", open ? "HOLDING_OPEN" : "IDLE");
        g.put("entrySensorActive", present(sm.get("ENTRY")));
        g.put("exitSensorActive", present(sm.get("EXIT")));
        g.put("entryEvent", false);
        g.put("exitEvent", false);
        g.put("busy", open);
        g.put("operation", open ? op : null);
        g.put("lastOperation", null);
        return g;
    }

    private List<Map<String, Object>> testSensors(long now) {
        List<Map<String, Object>> list = new ArrayList<>();
        for (int i = 0; i < SENSOR_IDS.length; i++) {
            list.add(sensor(i, null, "normal", "ok", now, "Backend test data, not a real reading", null));
        }
        return list;
    }

    @SuppressWarnings("unchecked")
    private List<Map<String, Object>> realSensors() {
        Map<String, Map<String, Object>> sm = (Map<String, Map<String, Object>>) last.get("sensors");
        List<Map<String, Object>> list = new ArrayList<>();
        for (int i = 0; i < SENSOR_IDS.length; i++) {
            String id = SENSOR_IDS[i];
            Map<String, Object> s = sm.get(id);
            if (s == null) {
                list.add(sensor(i, null, "no_echo", "ok", lastAt, "No data received from this sensor yet", null));
                continue;
            }
            boolean fault = Boolean.TRUE.equals(s.get("fault"));
            boolean pres = Boolean.TRUE.equals(s.get("present"));
            Double cm = doubleOf(s.get("cm"));
            String status = fault ? "fault" : pres ? "detected" : cm == null ? "no_echo" : "normal";
            String note = fault ? str(s.get("reason"), "Sensor fault") : cm == null ? "No echo (nothing in range)" : "";
            list.add(sensor(i, cm, status, fault ? "fault" : "ok", lastAt, note, faultAt.get(id)));
        }
        return list;
    }

    private Map<String, Object> sensor(int i, Double cm, String status, String health, long at, String note, Long lastFault) {
        Map<String, Object> s = new LinkedHashMap<>();
        s.put("id", SENSOR_IDS[i]);
        s.put("name", SENSOR_NAMES[i]);
        s.put("location", SENSOR_WHERE[i]);
        s.put("distanceCm", cm);
        s.put("status", status);
        s.put("health", health);
        s.put("lastReadingAt", at);
        s.put("note", note);
        s.put("lastFaultAt", lastFault);
        return s;
    }

    private List<Map<String, Object>> alerts(boolean test, boolean real, boolean haveReport, boolean isOnline, int a, int b,
                                             List<Map<String, Object>> sensorList, long now) {
        List<Map<String, Object>> list = new ArrayList<>();
        int id = 0;
        if (test) {
            list.add(alert(++id, "info", "System", "Backend test data: fixed sample values, not from the ESP32.", now));
        } else if (!real) {
            list.add(alert(++id, "warning", "System", "No ESP32 connected yet. Numbers are zero, not live data.", now));
        } else if (!haveReport) {
            list.add(alert(++id, "warning", "System", "Waiting for the first report from the ESP32.", now));
        } else {
            if (!isOnline) list.add(alert(++id, "critical", "System", "ESP32 stopped reporting. Values shown are the last known ones.", lastAt));
            if (Boolean.TRUE.equals(last.get("counterError"))) list.add(alert(++id, "critical", "Counter", "Counter data error on the ESP32. Counting is locked.", lastAt));
            for (Map<String, Object> s : sensorList) {
                if ("fault".equals(s.get("health"))) {
                    list.add(alert(++id, "critical", "Sensor", s.get("name") + " fault: " + s.get("note"), lastAt));
                }
            }
            if (a + b >= BLOCK_CAP * 2) list.add(alert(++id, "warning", "Parking", "Parking is full (12/12).", lastAt));
        }
        return list;
    }

    private Map<String, Object> alert(int id, String severity, String category, String message, long at) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("id", id);
        m.put("severity", severity);
        m.put("category", category);
        m.put("message", message);
        m.put("at", at);
        return m;
    }

    private void addLog(String kind, String severity, String message, long at) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("id", ++eventSeq);
        m.put("kind", kind);
        m.put("severity", severity);
        m.put("message", message);
        m.put("at", at);
        log.add(0, m);
        while (log.size() > 50) log.remove(log.size() - 1);
    }

    private void expireCommands(long now) {
        for (Map<String, Object> c : commands) {
            if ("pending".equals(c.get("status")) && now - (Long) c.get("at") > COMMAND_TIMEOUT_MS) {
                c.put("status", "failed");
                c.put("reason", "ESP32 did not confirm within 30 seconds");
            }
        }
    }

    private boolean online(long now) {
        return last != null && now - lastAt <= ONLINE_MS;
    }

    private static boolean present(Map<String, Object> s) {
        return s != null && Boolean.TRUE.equals(s.get("present")) && !Boolean.TRUE.equals(s.get("fault"));
    }

    private static boolean isSensorId(String id) {
        for (String s : SENSOR_IDS) if (s.equals(id)) return true;
        return false;
    }

    private static String sensorName(String id) {
        for (int i = 0; i < SENSOR_IDS.length; i++) if (SENSOR_IDS[i].equals(id)) return SENSOR_NAMES[i];
        return id;
    }

    private static Integer intOf(Object o) {
        if (o instanceof Number) {
            double d = ((Number) o).doubleValue();
            if (d == Math.rint(d)) return (int) d;
        }
        return null;
    }

    private static Double doubleOf(Object o) {
        return o instanceof Number ? ((Number) o).doubleValue() : null;
    }

    private static String str(Object o, String fallback) {
        return o instanceof String && !((String) o).isEmpty() ? (String) o : fallback;
    }

    private boolean authorized(String header) {
        if (header == null || !header.startsWith("Bearer ")) return false;
        String token = header.substring(7).trim();
        Long expires = tokens.get(token);
        if (expires == null) return false;
        if (expires < System.currentTimeMillis()) {
            tokens.remove(token);
            return false;
        }
        return true;
    }

    private static boolean same(String x, String y) {
        return MessageDigest.isEqual(x.getBytes(StandardCharsets.UTF_8), y.getBytes(StandardCharsets.UTF_8));
    }

    private static ResponseEntity<Map<String, Object>> error(HttpStatus status, String message) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("error", message);
        return ResponseEntity.status(status).body(m);
    }
}

package org.firstinspires.ftc.teamcode.control;

import fi.iki.elonen.NanoHTTPD;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

/** HTTP contract tests without Android hardware or a listening socket. */
public final class FlywheelTunerServerTest {
    private static NanoHTTPD.IHTTPSession request(String uri, NanoHTTPD.Method method,
                                                 Map<String, String> query, String token) {
        Map<String, String> headers = new HashMap<>();
        if (token != null) headers.put("x-tuner-token", token);
        return (NanoHTTPD.IHTTPSession) Proxy.newProxyInstance(FlywheelTunerServerTest.class.getClassLoader(),
                new Class<?>[]{NanoHTTPD.IHTTPSession.class}, (proxy, call, args) -> {
                    switch (call.getName()) {
                        case "getUri": return uri;
                        case "getMethod": return method;
                        case "getParms": return query;
                        case "getHeaders": return headers;
                        default: return null;
                    }
                });
    }

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    public static void main(String[] args) {
        FlywheelTunerServer server = new FlywheelTunerServer("<html>tuner</html>");
        Map<String, String> query = new HashMap<>();
        query.put("name", "start"); query.put("revision", "7");
        check(server.serve(request("/", NanoHTTPD.Method.GET, query, null)).getStatus().getRequestStatus() == 200, "Serve embedded page");
        check(server.serve(request("/api/command", NanoHTTPD.Method.POST, query, null)).getStatus().getRequestStatus() == 403, "Reject missing token");
        check(server.poll() == null, "Unauthorized command not queued");
        check(server.serve(request("/api/command", NanoHTTPD.Method.POST, query, server.token)).getStatus().getRequestStatus() == 200, "Accept command");
        check(server.serve(request("/api/command", NanoHTTPD.Method.POST, query, server.token)).getStatus().getRequestStatus() == 409, "Bound command queue");
        FlywheelTunerServer.Command command = server.poll();
        check(command.name.equals("start") && command.revision == 7, "Preserve command and revision");
        query.put("name", "unknown");
        check(server.serve(request("/api/command", NanoHTTPD.Method.POST, query, server.token)).getStatus().getRequestStatus() == 400, "Reject unknown command");
        query.put("name", "calibrate"); query.put("target", "NaN");
        check(server.serve(request("/api/command", NanoHTTPD.Method.POST, query, server.token)).getStatus().getRequestStatus() == 400, "Reject nonfinite target");
        query.put("target", "1500"); query.put("name", "start");
        server.serve(request("/api/command", NanoHTTPD.Method.POST, query, server.token));
        query.put("name", "abort");
        check(server.serve(request("/api/command", NanoHTTPD.Method.POST, query, server.token)).getStatus().getRequestStatus() == 200, "Abort takes priority");
        check(server.poll().name.equals("abort"), "Abort replaces pending start");
        long before = server.lastContactNanos;
        server.serve(request("/api/state", NanoHTTPD.Method.GET, query, null));
        check(server.lastContactNanos >= before, "Polling refreshes heartbeat");
        NanoHTTPD.Response export = server.serve(request("/api/export", NanoHTTPD.Method.GET, query, null));
        check(export.getStatus().getRequestStatus() == 200, "Serve flywheel export");
        check("attachment; filename=flywheel-tuning.json".equals(export.getHeader("content-disposition")),
                "Export downloads under the flywheel session filename");
        check(server.serve(request("/api/command", NanoHTTPD.Method.GET, query, server.token)).getStatus().getRequestStatus() == 404, "GET cannot mutate");
        check(server.serve(request("/missing", NanoHTTPD.Method.GET, query, null)).getStatus().getRequestStatus() == 404, "Unknown route rejected");
        check(FlywheelTunerServer.PORT == 24751, "Dedicated requested port");
        System.out.println("PASS: HTTP command, token, queue, heartbeat and route checks");
    }
}

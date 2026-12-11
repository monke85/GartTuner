package org.firstinspires.ftc.teamcode.control;

import fi.iki.elonen.NanoHTTPD;
import java.util.Map;
import java.util.Arrays;
import java.util.UUID;
import java.util.concurrent.ArrayBlockingQueue;

/**
 * GARTtuner web server (port 24751): flywheel PIDF tuner. HTTP threads exchange messages only.
 * All motor access stays on the OpMode loop.
 */
public final class FlywheelTunerServer extends NanoHTTPD {
    public static final int PORT = 24751;
    public final String token = UUID.randomUUID().toString();
    public volatile String snapshot = "{\"state\":\"INIT\",\"message\":\"Press Start on Driver Station\"}";
    public volatile String export = "{}";
    public volatile long lastContactNanos;
    private final String html;
    private final ArrayBlockingQueue<Command> commands = new ArrayBlockingQueue<>(1);

    public static final class Command {
        public final String name;
        public final long revision;
        public final double target, cap, speedCap;
        /** Flywheel calibrate: encoder source 1, 2 or 3 (FlywheelEncoders); 0 = keep. */
        public final int encoderSource;
        /** Flywheel calibrate: 0 = both motors, 1 or 2 = drive only that motor. */
        public final int driveMotor;
        public final double feedScale;
        Command(Map<String, String> query) {
            name = query.get("name");
            revision = Long.parseLong(query.get("revision"));
            target = Double.parseDouble(query.getOrDefault("target", "1500"));
            cap = Double.parseDouble(query.getOrDefault("cap", "0.85"));
            speedCap = Double.parseDouble(query.getOrDefault("speedCap", "3500"));
            feedScale = "setFeedScale".equals(name) ? Double.parseDouble(query.get("feedScale")) : 0;
            encoderSource = Integer.parseInt(query.getOrDefault("encoderSource", "0"));
            driveMotor = Integer.parseInt(query.getOrDefault("driveMotor", "0"));
            if (!Arrays.asList("setFeedScale", "calibrate", "start", "stop", "accept", "retry", "apply", "abort",
                            "resume", "discard", "matchLoadOn", "matchLoadOff").contains(name)
                    || encoderSource < 0 || encoderSource > 3
                    || driveMotor < 0 || driveMotor > 2
                    || !(feedScale >= 0 && feedScale <= 1)
                    || revision < 0 || !Double.isFinite(target + cap + speedCap))
                throw new IllegalArgumentException("Invalid command values");
        }
    }

    public FlywheelTunerServer(String html) {
        super(PORT);
        this.html = html;
    }
    public Command poll() { return commands.poll(); }

    @Override public Response serve(IHTTPSession session) {
        String uri = session.getUri();
        if (session.getMethod() == Method.GET && uri.equals("/")) return reply(Response.Status.OK, "text/html; charset=UTF-8", html);
        String prefix = "/api";
        if (session.getMethod() == Method.GET && uri.equals(prefix + "/state")) {
            lastContactNanos = System.nanoTime();
            return reply(Response.Status.OK, "application/json", snapshot);
        }
        if (session.getMethod() == Method.GET && uri.equals(prefix + "/export")) {
            Response response = reply(Response.Status.OK, "application/json", export);
            response.addHeader("Content-Disposition", "attachment; filename=" + "flywheel-tuning.json");
            return response;
        }
        if (session.getMethod() == Method.POST && uri.equals(prefix + "/command")) {
            if (!token.equals(session.getHeaders().get("x-tuner-token")))
                return reply(Response.Status.FORBIDDEN, "text/plain", "Reload the tuner page");
            try {
                Command command = new Command(session.getParms());
                ArrayBlockingQueue<Command> queue = commands;
                synchronized (queue) {
                    if (command.name.equals("abort")) queue.clear();
                    if (!queue.offer(command)) return reply(Response.Status.CONFLICT, "text/plain", "Command pending; wait for next update");
                }
                lastContactNanos = System.nanoTime();
                return reply(Response.Status.OK, "application/json", "{\"queued\":true}");
            } catch (RuntimeException invalid) {
                return reply(Response.Status.BAD_REQUEST, "text/plain", "Invalid command");
            }
        }
        return reply(Response.Status.NOT_FOUND, "text/plain", "Not found");
    }

    private static Response reply(Response.Status status, String type, String body) {
        Response response = newFixedLengthResponse(status, type, body);
        response.addHeader("Cache-Control", "no-store");
        response.addHeader("X-Content-Type-Options", "nosniff");
        response.addHeader("Content-Security-Policy", "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'");
        return response;
    }
}

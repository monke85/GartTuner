package org.firstinspires.ftc.teamcode.control;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;

/**
 * Tuner progress on the Control Hub's storage (the OpMode passes /sdcard/FIRST/GAtuner), so a lost Wi-Fi link
 * or a stopped OpMode does not lose recorded data or results. Each file is written to a temporary name and
 * then renamed, so a power cut mid-write leaves the previous version intact. Pure Java.
 */
public final class TunerStorage {
    private final File folder;

    public TunerStorage(File folder) {
        this.folder = folder;
    }

    public File folder() {
        return folder;
    }

    /** Writes the text; returns null on success, else why it failed (never throws: tuning goes on). */
    public String write(String name, String text) {
        try {
            if (!folder.isDirectory() && !folder.mkdirs()) return "Cannot create " + folder;
            File target = new File(folder, name);
            File temporary = new File(folder, name + ".tmp");
            try (OutputStream out = new FileOutputStream(temporary)) {
                out.write(text.getBytes(StandardCharsets.UTF_8));
                out.flush();
            }
            if (target.exists() && !target.delete()) return "Cannot replace " + target;
            if (!temporary.renameTo(target)) return "Cannot rename " + temporary;
            return null;
        } catch (IOException | RuntimeException failure) {
            return "Saving " + name + " failed: " + failure.getMessage();
        }
    }

    /** The file's text, or null when it does not exist or cannot be read. */
    public String read(String name) {
        File file = new File(folder, name);
        if (!file.isFile()) return null;
        try (InputStream in = new FileInputStream(file)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[8192];
            int length;
            while ((length = in.read(buffer)) != -1) bytes.write(buffer, 0, length);
            return bytes.toString("UTF-8");
        } catch (IOException | RuntimeException failure) {
            return null;
        }
    }

    public boolean delete(String name) {
        File file = new File(folder, name);
        return !file.exists() || file.delete();
    }
}

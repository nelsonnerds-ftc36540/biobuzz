package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.NetworkInterface;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

@Disabled
@TeleOp(name = "Limelight 3A Tuning Dashboard", group = "Vision")
public class LimelightTuningOpMode extends LinearOpMode {

    private Limelight3A limelight;
    private volatile String limelightIp = null;
    private InetAddress localUsbBindAddress = null;
    private final List<ServerSocket> activeServers = new ArrayList<>();
    private volatile boolean isRunning = false;

    @Override
    public void runOpMode() throws InterruptedException {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.start();

        telemetry.addLine("Scanning USB subnet for Limelight 3A...");
        telemetry.update();

        // 1. Find the USB interface and locate the exact IP listening on port 5801
        discoverLimelightOnUsb();

        if (limelightIp == null) {
            telemetry.addLine("ERROR: Could not find Limelight on port 5801!");
            telemetry.addLine("Check USB-C cable (must be data-capable) and blue USB 3.0 port.");
            telemetry.update();
            waitForStart();
            limelight.stop();
            return;
        }

        // 2. Start TCP port forwarders for ports 5800-5809
        isRunning = true;
        for (int port = 5800; port <= 5809; port++) {
            startForwarder(port);
        }

        telemetry.addData("FOUND Limelight IP", limelightIp);
        telemetry.addData("Local USB IP", localUsbBindAddress.getHostAddress());
        telemetry.addLine("Open browser to: http://192.168.43.1:5801");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();
            telemetry.addData("Limelight IP", limelightIp);
            if (result != null && result.isValid()) {
                telemetry.addData("Target Valid", true);
                telemetry.addData("tx", "%.2f deg", result.getTx());
                telemetry.addData("ty", "%.2f deg", result.getTy());
                telemetry.addData("ta", "%.2f%%", result.getTa());
            } else {
                telemetry.addData("Target Valid", false);
            }
            telemetry.update();
        }

        isRunning = false;
        limelight.stop();
        stopAllForwarders();
    }

    private void discoverLimelightOnUsb() {
        try {
            for (NetworkInterface intf : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                if (!intf.isUp() || intf.isLoopback()) continue;

                for (InetAddress addr : Collections.list(intf.getInetAddresses())) {
                    if (addr instanceof Inet4Address) {
                        String localIp = addr.getHostAddress();
                        if (localIp == null || localIp.startsWith("192.168.43.")) continue;

                        telemetry.addData("Scanning Interface " + intf.getName(), localIp);
                        telemetry.update();

                        String prefix = localIp.substring(0, localIp.lastIndexOf('.') + 1);
                        ExecutorService pool = Executors.newFixedThreadPool(32);

                        for (int i = 1; i <= 254; i++) {
                            final String candidateIp = prefix + i;
                            if (candidateIp.equals(localIp)) continue;

                            pool.submit(() -> {
                                if (limelightIp != null) return;
                                try (Socket probe = new Socket()) {
                                    probe.bind(new InetSocketAddress(addr, 0));
                                    probe.connect(new InetSocketAddress(candidateIp, 5801), 250);
                                    limelightIp = candidateIp;
                                    localUsbBindAddress = addr;
                                } catch (IOException ignored) {
                                }
                            });
                        }

                        pool.shutdown();
                        pool.awaitTermination(3, TimeUnit.SECONDS);

                        if (limelightIp != null) return;
                    }
                }
            }
        } catch (Exception e) {
            telemetry.addData("Scan Error", e.getMessage());
        }
    }

    private void startForwarder(final int port) {
        Thread serverThread = new Thread(() -> {
            try (ServerSocket serverSocket = new ServerSocket(port)) {
                synchronized (activeServers) {
                    activeServers.add(serverSocket);
                }
                while (isRunning && !serverSocket.isClosed()) {
                    Socket clientSocket = serverSocket.accept();
                    new Thread(() -> handleClient(clientSocket, port)).start();
                }
            } catch (IOException ignored) {
            }
        });
        serverThread.setDaemon(true);
        serverThread.start();
    }

    private void handleClient(Socket clientSocket, int port) {
        Socket targetSocket = new Socket();
        try {
            if (localUsbBindAddress != null) {
                targetSocket.bind(new InetSocketAddress(localUsbBindAddress, 0));
            }
            targetSocket.connect(new InetSocketAddress(limelightIp, port), 2000);

            try (InputStream clientIn = clientSocket.getInputStream();
                 OutputStream clientOut = clientSocket.getOutputStream();
                 InputStream targetIn = targetSocket.getInputStream();
                 OutputStream targetOut = targetSocket.getOutputStream()) {

                Thread clientToTarget = new Thread(() -> pipeStreams(clientIn, targetOut));
                clientToTarget.setDaemon(true);
                clientToTarget.start();

                pipeStreams(targetIn, clientOut);
            }
        } catch (IOException e) {
            telemetry.addData("Socket Error (" + limelightIp + ":" + port + ")", e.getMessage());
            telemetry.update();
        } finally {
            try {
                targetSocket.close();
                clientSocket.close();
            } catch (IOException ignored) {
            }
        }
    }

    private void pipeStreams(InputStream in, OutputStream out) {
        int bufferSize = 4096;
        byte[] buffer = new byte[bufferSize];
        int bytesRead;
        try {
            while (isRunning && (bytesRead = in.read(buffer)) != -1) {
                out.write(buffer, 0, bytesRead);
                out.flush();
            }
        } catch (IOException ignored) {
        }
    }

    private void stopAllForwarders() {
        synchronized (activeServers) {
            for (ServerSocket server : activeServers) {
                try {
                    server.close();
                } catch (IOException ignored) {
                }
            }
            activeServers.clear();
        }
    }
}

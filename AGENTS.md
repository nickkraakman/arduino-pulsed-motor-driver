# AGENTS.md

## Cursor Cloud specific instructions

### Project overview

Arduino Pulsed Motor Driver — an Arduino firmware (`.ino`) paired with a Node.js web dashboard under `serial/`. The dashboard reads serial telemetry from an Arduino and displays real-time RPM, duty cycle, pulse duration, pulse delay, period, and voltage via Socket.IO.

### Node.js version

This project requires **Node.js 16** (`serialport` v9 native bindings do not compile on Node 18+). Use `nvm use 16` before running anything.

### Running the dashboard

See `serial/README.md` for the standard steps. The key commands:

```
cd serial
npm install
npm start        # runs both server.js (port 3000) and live-server (port 8080) via concurrently
```

### No Arduino hardware

Without a physical Arduino, `server.js` will emit a serial port error but the Socket.IO server on port 3000 still starts. To test the dashboard with mock data, run `mock-arduino.js` instead of `server.js`:

```
cd serial
node mock-arduino.js   # Socket.IO mock on port 3000
npx live-server --port=8080 --no-browser   # dashboard on port 8080
```

Then open `http://127.0.0.1:8080` in a browser.

### Lint / Tests

Run from the `serial/` directory:

```
npm run lint    # ESLint (config in .eslintrc.json)
npm test        # Jest (tests in __tests__/)
```

The parsing logic lives in `parse-serial.js` (extracted from `server.js` for testability). Tests cover CSV parsing, Socket.IO integration, and mock data range validation.

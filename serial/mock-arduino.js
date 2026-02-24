const httpServer = require("http").createServer()
const io = require("socket.io")(httpServer, {
  cors: {
    origin: "http://127.0.0.1:8080",
  },
})

httpServer.listen(3000, function () {
  console.log("Mock Arduino server listening on port 3000")
})

let seconds = 0

setInterval(function () {
  const rpm = (300 + Math.sin(seconds * 0.1) * 50).toFixed(1)
  const duty = (25 + Math.random() * 5).toFixed(1)
  const pulseTime = (1200 + Math.random() * 100).toFixed(0)
  const pulseDelay = (800 + Math.random() * 50).toFixed(0)
  const period = (3300 + Math.random() * 200).toFixed(0)
  const pulseDegrees = (45 + Math.random() * 10).toFixed(1)
  const voltage = (12.1 + Math.random() * 0.3).toFixed(2)

  const dataObject = {
    rpm: rpm,
    duty: duty,
    pulseTime: pulseTime,
    pulseDelay: pulseDelay,
    period: period,
    pulseDegrees: pulseDegrees,
    voltage: voltage,
  }

  io.sockets.emit("arduino", dataObject)
  console.log("Sent:", JSON.stringify(dataObject))
  seconds++
}, 1000)

io.on("connection", function (socket) {
  console.log("Browser client connected")
  socket.on("disconnect", function () {
    console.log("Socket disconnected")
  })
})

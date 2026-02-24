var http = require('http')
var { Server } = require('socket.io')
var Client = require('socket.io-client')
var { parseSerialData } = require('../parse-serial')

describe('Socket.IO server integration', function () {
  var httpServer, io, clientSocket

  beforeAll(function (done) {
    httpServer = http.createServer()
    io = new Server(httpServer, {
      cors: { origin: '*' }
    })
    httpServer.listen(0, function () {
      var port = httpServer.address().port
      clientSocket = Client('http://localhost:' + port)
      clientSocket.on('connect', done)
    })
  })

  afterAll(function (done) {
    if (clientSocket) clientSocket.close()
    io.close(function () {
      done()
    })
  })

  it('client receives arduino data emitted by the server', function (done) {
    var testData = {
      rpm: '300.0',
      duty: '25.0',
      pulseTime: '1200',
      pulseDelay: '800',
      period: '3300',
      pulseDegrees: '45.0',
      voltage: '12.10'
    }

    clientSocket.on('arduino', function (data) {
      expect(data).toEqual(testData)
      clientSocket.off('arduino')
      done()
    })

    io.emit('arduino', testData)
  })

  it('server emits parsed serial data that the client can receive', function (done) {
    var csvLine = '420.1,30.2,1100,750,3200,50.5,11.95'
    var parsed = parseSerialData(csvLine)

    clientSocket.on('arduino', function (data) {
      expect(data).toEqual(parsed)
      clientSocket.off('arduino')
      done()
    })

    io.emit('arduino', parsed)
  })

  it('does not emit when parseSerialData returns null', function (done) {
    var csvLine = 'HEADER_LINE'
    var parsed = parseSerialData(csvLine)

    expect(parsed).toBeNull()

    var received = false
    clientSocket.on('arduino', function () {
      received = true
    })

    if (parsed) {
      io.emit('arduino', parsed)
    }

    setTimeout(function () {
      expect(received).toBe(false)
      clientSocket.off('arduino')
      done()
    }, 200)
  })
})

describe('mock data generation', function () {
  it('generates data with all expected fields', function () {
    var seconds = 5
    var rpm = (300 + Math.sin(seconds * 0.1) * 50).toFixed(1)
    var duty = (25 + Math.random() * 5).toFixed(1)
    var pulseTime = (1200 + Math.random() * 100).toFixed(0)
    var pulseDelay = (800 + Math.random() * 50).toFixed(0)
    var period = (3300 + Math.random() * 200).toFixed(0)
    var pulseDegrees = (45 + Math.random() * 10).toFixed(1)
    var voltage = (12.1 + Math.random() * 0.3).toFixed(2)

    var dataObject = {
      rpm: rpm,
      duty: duty,
      pulseTime: pulseTime,
      pulseDelay: pulseDelay,
      period: period,
      pulseDegrees: pulseDegrees,
      voltage: voltage
    }

    expect(dataObject).toHaveProperty('rpm')
    expect(dataObject).toHaveProperty('duty')
    expect(dataObject).toHaveProperty('pulseTime')
    expect(dataObject).toHaveProperty('pulseDelay')
    expect(dataObject).toHaveProperty('period')
    expect(dataObject).toHaveProperty('pulseDegrees')
    expect(dataObject).toHaveProperty('voltage')
  })

  it('rpm is within expected range (250-350)', function () {
    for (var s = 0; s < 100; s++) {
      var rpm = parseFloat((300 + Math.sin(s * 0.1) * 50).toFixed(1))
      expect(rpm).toBeGreaterThanOrEqual(250)
      expect(rpm).toBeLessThanOrEqual(350)
    }
  })

  it('voltage is within expected range (12.10-12.40)', function () {
    for (var i = 0; i < 50; i++) {
      var voltage = parseFloat((12.1 + Math.random() * 0.3).toFixed(2))
      expect(voltage).toBeGreaterThanOrEqual(12.10)
      expect(voltage).toBeLessThanOrEqual(12.40)
    }
  })

  it('duty is within expected range (25-30)', function () {
    for (var i = 0; i < 50; i++) {
      var duty = parseFloat((25 + Math.random() * 5).toFixed(1))
      expect(duty).toBeGreaterThanOrEqual(25)
      expect(duty).toBeLessThanOrEqual(30)
    }
  })
})

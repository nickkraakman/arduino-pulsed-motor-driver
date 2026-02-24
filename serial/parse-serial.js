/**
 * Parse a CSV data line from the Arduino serial output.
 *
 * Expected CSV format (7 fields):
 *   rpm,duty,pulseTime,pulseDelay,period,pulseDegrees,voltage
 *
 * Returns null for header lines or incomplete data.
 */
function parseSerialData(csvLine) {
  var dataArray = csvLine.split(',')

  if (!dataArray[1]) {
    return null
  }

  return {
    rpm: dataArray[0],
    duty: dataArray[1],
    pulseTime: dataArray[2],
    pulseDelay: dataArray[3],
    period: dataArray[4],
    pulseDegrees: dataArray[5],
    voltage: dataArray[6]
  }
}

module.exports = { parseSerialData }

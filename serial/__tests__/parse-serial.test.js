var { parseSerialData } = require('../parse-serial')

describe('parseSerialData', function () {
  it('parses a valid CSV line into a data object', function () {
    var csv = '350.2,25.5,1200,800,3300,45.0,12.15'
    var result = parseSerialData(csv)

    expect(result).toEqual({
      rpm: '350.2',
      duty: '25.5',
      pulseTime: '1200',
      pulseDelay: '800',
      period: '3300',
      pulseDegrees: '45.0',
      voltage: '12.15'
    })
  })

  it('returns null for a header-only line (no commas)', function () {
    var result = parseSerialData('RPM')
    expect(result).toBeNull()
  })

  it('returns null for an empty string', function () {
    var result = parseSerialData('')
    expect(result).toBeNull()
  })

  it('handles a line with only the first field', function () {
    var result = parseSerialData('350.2')
    expect(result).toBeNull()
  })

  it('returns object with undefined fields when CSV has fewer than 7 values', function () {
    var csv = '350.2,25.5,1200'
    var result = parseSerialData(csv)

    expect(result).not.toBeNull()
    expect(result.rpm).toBe('350.2')
    expect(result.duty).toBe('25.5')
    expect(result.pulseTime).toBe('1200')
    expect(result.pulseDelay).toBeUndefined()
    expect(result.period).toBeUndefined()
    expect(result.pulseDegrees).toBeUndefined()
    expect(result.voltage).toBeUndefined()
  })

  it('handles zero values correctly', function () {
    var csv = '0,0,0,0,0,0,0'
    var result = parseSerialData(csv)

    expect(result).toEqual({
      rpm: '0',
      duty: '0',
      pulseTime: '0',
      pulseDelay: '0',
      period: '0',
      pulseDegrees: '0',
      voltage: '0'
    })
  })

  it('preserves whitespace in values (no trimming)', function () {
    var csv = ' 350.2 , 25.5 ,1200,800,3300,45.0,12.15'
    var result = parseSerialData(csv)

    expect(result.rpm).toBe(' 350.2 ')
    expect(result.duty).toBe(' 25.5 ')
  })

  it('handles extra comma-separated fields gracefully', function () {
    var csv = '350.2,25.5,1200,800,3300,45.0,12.15,extra1,extra2'
    var result = parseSerialData(csv)

    expect(result.rpm).toBe('350.2')
    expect(result.voltage).toBe('12.15')
  })
})

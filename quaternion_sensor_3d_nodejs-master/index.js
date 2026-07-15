/**************************************************************************
 Serves static content in Public folder to browser
**************************************************************************/

var express = require('express')
var app = express();
const server_port = 3000

app.use(express.static(__dirname + '/public'));
app.listen(server_port, () => console.log(`App listening on port ${server_port}!`))

/**************************************************************************
 Reads quaternion data from serial port and sends it over the websocket
**************************************************************************/

/*const SerialPort = require('serialport')
const port = new SerialPort('COM5', { baudRate: 115200 })

const Readline = require('@serialport/parser-readline')
const parser = port.pipe(new Readline({ delimiter: '\n' }))

parser.on('data', function(data) {
  if (ws != null) {
     ws.send(data);
  }
})

parser.on('data', function(data) {
  // 1. Print the raw data to your Node.js terminal window to verify it's arriving
  console.log("Received from ESP32:", data);

  if (ws != null) {
     ws.send(data);
  } else {
     console.log("WebSocket client not connected yet...");
  }
})*/

/**************************************************************************
 Reads quaternion data from serial port and sends it over the websocket
**************************************************************************/

const SerialPort = require('serialport')
const port = new SerialPort('COM5', { baudRate: 115200 }) // Adjust COM port if needed

const Readline = require('@serialport/parser-readline')
const parser = port.pipe(new Readline({ delimiter: '\n' }))

parser.on('data', function(data) {
  // Use a regular expression to cleanly extract the floating-point values
  const match = data.toString().match(/qW:\s*([\d.-]+)\s+qX:\s*([\d.-]+)\s+qY:\s*([\d.-]+)\s+qZ:\s*([\d.-]+)/);
  
  if (match && ws != null) {
    // Construct the exact JSON object shape that your index.html expects
    const jsonPayload = {
      quat_w: parseFloat(match[1]),
      quat_x: parseFloat(match[2]),
      quat_y: parseFloat(match[3]),
      quat_z: parseFloat(match[4])
    };

    // Send it as a JSON string stringified for JSON.parse()
    ws.send(JSON.stringify(jsonPayload));
  }
})

/**************************************************************************
 Websocket server that communicates with browser
**************************************************************************/

const WebSocket = require('ws');
 
const wss = new WebSocket.Server({ port: 8080 });
var ws = null;
 
wss.on('connection', function connection(_ws) {
  ws = _ws;
});
# Live Browser Probe Report (`logitech_c920` on `/dev/video5` + Real `C505e` Control on `/dev/video0`)

## Summary

- **Video Loop (`portrait_loop.mp4`, 60f 1080p30 with `alls=8` baked spatial grain)**: `dtMsStddev=0.457 ms`, `dtMsMin=32.7/32.4 ms`, `variance=10.1302` (`min=9.2746`, `dark=4.4221`, `bright=12.4798`), `sharpness rmsDelta=49.734`, `focusDistance rmsDelta=21.1708`, `settle90=261/292/458 ms`, `modes=36/36`, `bitrate=3507 kbps @ 29.99 fps`
- **Static Image (`image.png`)**: `dtMsStddev=0.49 ms`, `dtMsMin=31.8/31.6 ms`, `variance=10.2622` (`dark=4.3822`, `bright=12.6163`), `focusDistance rmsDelta=19.9066`, `settle90=269/269/470 ms`, `modes=36/36`, `bitrate=3423.3 kbps @ 29.99 fps`

## Real USB Hardware Control Experiment (`C505e HD Webcam`, `046d:08e4`, `/dev/video0`, No Shim)

```json
{
  "targetDevice": {
    "kind": "videoinput",
    "label": "C505e HD Webcam",
    "deviceId": "e40721cde9019c6806c6d4af06b4a0b8937a9443358062c242a8509c50bb7093",
    "groupId": "99bda03a72da4e36f0f09ff58ae9162628f370e7029656b00cf16821d455d54e"
  },
  "sharedGroupIdAudioInputs": [
    {
      "label": "C505e HD Webcam Mono",
      "deviceId": "18f3d75b2884081a358126c1a884a09ef25414758727875d739c83e958d71483",
      "groupId": "99bda03a72da4e36f0f09ff58ae9162628f370e7029656b00cf16821d455d54e"
    }
  ],
  "capabilities": {
    "aspectRatio": {
      "max": 1280,
      "min": 0.0010416666666666667
    },
    "brightness": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "colorTemperature": {
      "max": 10000,
      "min": 0,
      "step": 10
    },
    "contrast": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "deviceId": "e40721cde9019c6806c6d4af06b4a0b8937a9443358062c242a8509c50bb7093",
    "exposureMode": [
      "manual",
      "continuous"
    ],
    "exposureTime": {
      "max": 10000,
      "min": 1,
      "step": 1
    },
    "facingMode": [],
    "frameRate": {
      "max": 30,
      "min": 0
    },
    "groupId": "99bda03a72da4e36f0f09ff58ae9162628f370e7029656b00cf16821d455d54e",
    "height": {
      "max": 960,
      "min": 1
    },
    "resizeMode": [
      "none",
      "crop-and-scale"
    ],
    "saturation": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "sharpness": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "whiteBalanceMode": [
      "manual",
      "continuous"
    ],
    "width": {
      "max": 1280,
      "min": 1
    }
  },
  "deviceCapabilities": {
    "aspectRatio": {
      "max": 1280,
      "min": 0.0010416666666666667
    },
    "deviceId": "e40721cde9019c6806c6d4af06b4a0b8937a9443358062c242a8509c50bb7093",
    "facingMode": [],
    "frameRate": {
      "max": 30,
      "min": 1
    },
    "groupId": "99bda03a72da4e36f0f09ff58ae9162628f370e7029656b00cf16821d455d54e",
    "height": {
      "max": 960,
      "min": 1
    },
    "resizeMode": [
      "none",
      "crop-and-scale"
    ],
    "width": {
      "max": 1280,
      "min": 1
    }
  },
  "settings": {
    "aspectRatio": 1.3333333333333333,
    "brightness": 128,
    "colorTemperature": 1530,
    "contrast": 32,
    "deviceId": "e40721cde9019c6806c6d4af06b4a0b8937a9443358062c242a8509c50bb7093",
    "exposureMode": "continuous",
    "exposureTime": 419,
    "frameRate": 30,
    "groupId": "99bda03a72da4e36f0f09ff58ae9162628f370e7029656b00cf16821d455d54e",
    "height": 960,
    "resizeMode": "none",
    "saturation": 32,
    "sharpness": 24,
    "whiteBalanceMode": "continuous",
    "width": 1280
  }
}
```

## Full Live JSON (`portrait_loop.mp4`)

```json
{
  "capabilities": {
    "aspectRatio": {
      "max": 1920,
      "min": 0.000925925925925926
    },
    "brightness": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "colorTemperature": {
      "max": 6500,
      "min": 2000,
      "step": 10
    },
    "contrast": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
    "exposureMode": [
      "manual",
      "continuous"
    ],
    "exposureTime": {
      "max": 2047,
      "min": 3,
      "step": 1
    },
    "facingMode": [],
    "focusDistance": {
      "max": 250,
      "min": 0,
      "step": 5
    },
    "focusMode": [
      "manual",
      "continuous"
    ],
    "frameRate": {
      "max": 30,
      "min": 0
    },
    "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
    "height": {
      "max": 1080,
      "min": 1
    },
    "resizeMode": [
      "none",
      "crop-and-scale"
    ],
    "saturation": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "sharpness": {
      "max": 255,
      "min": 0,
      "step": 1
    },
    "whiteBalanceMode": [
      "manual",
      "continuous"
    ],
    "width": {
      "max": 1920,
      "min": 1
    }
  },
  "continuousSettle": {
    "exposure": {
      "endValue": 126,
      "firstMovedMs": 161,
      "lastMovedMs": 760,
      "movedPast200ms": true,
      "samples": [
        {
          "tMs": 161,
          "value": 196
        },
        {
          "tMs": 261,
          "value": 120
        },
        {
          "tMs": 363,
          "value": 122
        },
        {
          "tMs": 464,
          "value": 126
        },
        {
          "tMs": 561,
          "value": 127
        },
        {
          "tMs": 661,
          "value": 127
        },
        {
          "tMs": 760,
          "value": 126
        },
        {
          "tMs": 867,
          "value": 126
        },
        {
          "tMs": 960,
          "value": 126
        },
        {
          "tMs": 1063,
          "value": 126
        },
        {
          "tMs": 1161,
          "value": 126
        },
        {
          "tMs": 1261,
          "value": 126
        },
        {
          "tMs": 1364,
          "value": 126
        },
        {
          "tMs": 1462,
          "value": 126
        },
        {
          "tMs": 1562,
          "value": 126
        },
        {
          "tMs": 1662,
          "value": 126
        },
        {
          "tMs": 1763,
          "value": 126
        },
        {
          "tMs": 1869,
          "value": 126
        },
        {
          "tMs": 1963,
          "value": 126
        },
        {
          "tMs": 2061,
          "value": 126
        }
      ],
      "settle90Ms": 261,
      "startValue": 300
    },
    "focus": {
      "endValue": 60,
      "firstMovedMs": 187,
      "lastMovedMs": 494,
      "movedPast200ms": true,
      "samples": [
        {
          "tMs": 187,
          "value": 115
        },
        {
          "tMs": 292,
          "value": 55
        },
        {
          "tMs": 395,
          "value": 50
        },
        {
          "tMs": 494,
          "value": 60
        },
        {
          "tMs": 591,
          "value": 60
        },
        {
          "tMs": 687,
          "value": 60
        },
        {
          "tMs": 788,
          "value": 60
        },
        {
          "tMs": 889,
          "value": 60
        },
        {
          "tMs": 988,
          "value": 60
        },
        {
          "tMs": 1087,
          "value": 60
        },
        {
          "tMs": 1191,
          "value": 60
        },
        {
          "tMs": 1292,
          "value": 60
        },
        {
          "tMs": 1387,
          "value": 60
        },
        {
          "tMs": 1488,
          "value": 60
        },
        {
          "tMs": 1585,
          "value": 60
        },
        {
          "tMs": 1687,
          "value": 60
        },
        {
          "tMs": 1788,
          "value": 60
        },
        {
          "tMs": 1887,
          "value": 60
        },
        {
          "tMs": 1984,
          "value": 60
        },
        {
          "tMs": 2093,
          "value": 60
        }
      ],
      "settle90Ms": 292,
      "startValue": 220
    },
    "whiteBalance": {
      "endValue": 5020,
      "firstMovedMs": 163,
      "lastMovedMs": 1163,
      "movedPast200ms": true,
      "samples": [
        {
          "tMs": 163,
          "value": 5660
        },
        {
          "tMs": 260,
          "value": 5390
        },
        {
          "tMs": 361,
          "value": 5200
        },
        {
          "tMs": 458,
          "value": 5090
        },
        {
          "tMs": 567,
          "value": 5040
        },
        {
          "tMs": 663,
          "value": 5020
        },
        {
          "tMs": 761,
          "value": 5010
        },
        {
          "tMs": 864,
          "value": 5010
        },
        {
          "tMs": 966,
          "value": 5010
        },
        {
          "tMs": 1061,
          "value": 5010
        },
        {
          "tMs": 1163,
          "value": 5020
        },
        {
          "tMs": 1260,
          "value": 5020
        },
        {
          "tMs": 1361,
          "value": 5020
        },
        {
          "tMs": 1459,
          "value": 5020
        },
        {
          "tMs": 1577,
          "value": 5020
        },
        {
          "tMs": 1682,
          "value": 5020
        },
        {
          "tMs": 1798,
          "value": 5020
        },
        {
          "tMs": 1896,
          "value": 5020
        },
        {
          "tMs": 1994,
          "value": 5020
        },
        {
          "tMs": 2099,
          "value": 5020
        }
      ],
      "settle90Ms": 458,
      "startValue": 6000
    }
  },
  "controls": {
    "allChangedPixels": true,
    "allResolved": true,
    "controls": [
      {
        "capability": {
          "max": 255,
          "min": 0,
          "step": 1
        },
        "control": "brightness",
        "fromValue": 25,
        "meanAbsDelta": 157.0856,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 158.6575,
        "settingsAfter": 229,
        "toValue": 229
      },
      {
        "capability": {
          "max": 255,
          "min": 0,
          "step": 1
        },
        "control": "contrast",
        "fromValue": 25,
        "meanAbsDelta": 56.099,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 62.3052,
        "settingsAfter": 229,
        "toValue": 229
      },
      {
        "capability": {
          "max": 255,
          "min": 0,
          "step": 1
        },
        "control": "saturation",
        "fromValue": 25,
        "meanAbsDelta": 13.4669,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 18.437,
        "settingsAfter": 229,
        "toValue": 229
      },
      {
        "capability": {
          "max": 255,
          "min": 0,
          "step": 1
        },
        "control": "sharpness",
        "fromValue": 25,
        "meanAbsDelta": 37.1097,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 49.734,
        "settingsAfter": 229,
        "toValue": 229
      },
      {
        "capability": {
          "max": 6500,
          "min": 2000,
          "step": 10
        },
        "control": "colorTemperature",
        "fromValue": 2450,
        "meanAbsDelta": 56.0072,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 74.6222,
        "settingsAfter": 6050,
        "toValue": 6050
      },
      {
        "capability": [
          "manual",
          "continuous"
        ],
        "control": "whiteBalanceMode",
        "fromValue": "manual",
        "meanAbsDelta": 11.6038,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 14.3318,
        "settingsAfter": "continuous",
        "toValue": "continuous"
      },
      {
        "capability": {
          "max": 2047,
          "min": 3,
          "step": 1
        },
        "control": "exposureTime",
        "fromValue": 40,
        "meanAbsDelta": 144.6276,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 150.5868,
        "settingsAfter": 303,
        "toValue": 900
      },
      {
        "capability": [
          "manual",
          "continuous"
        ],
        "control": "exposureMode",
        "fromValue": "manual",
        "meanAbsDelta": 83.9429,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 87.2126,
        "settingsAfter": "continuous",
        "toValue": "continuous"
      },
      {
        "capability": {
          "max": 250,
          "min": 0,
          "step": 5
        },
        "control": "focusDistance",
        "fromValue": 60,
        "meanAbsDelta": 14.7359,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 21.1708,
        "settingsAfter": 230,
        "toValue": 230
      },
      {
        "capability": [
          "manual",
          "continuous"
        ],
        "control": "focusMode",
        "fromValue": "manual",
        "meanAbsDelta": 13.9164,
        "pixelsChanged": true,
        "resolved": true,
        "rmsDelta": 20.0438,
        "settingsAfter": "continuous",
        "toValue": "continuous"
      }
    ],
    "testedCount": 10
  },
  "defaultsBaseline": {
    "interFrame": {
      "brightPatchVarianceMean": 12.5636,
      "compositorDtMsStddev": 14.657,
      "darkPatchVarianceMean": 4.3662,
      "dtMsMax": 66.6,
      "dtMsMean": 34.016,
      "dtMsMin": 32.7,
      "dtMsStddev": 4.716,
      "effectiveFps": 29.4,
      "framesMeasured": 50,
      "interFrameLumaVarianceMax": 10.8763,
      "interFrameLumaVarianceMean": 10.1606,
      "interFrameLumaVarianceMin": 9.5002,
      "zeroVarianceFrames": 0
    },
    "rtcStats": {
      "degradationPreference": "maintain-resolution",
      "encodedAt1080p": true,
      "inbound": {
        "bytesReceived": 976728,
        "frameHeight": 1080,
        "frameWidth": 1920,
        "framesDecoded": 60,
        "framesDropped": 0,
        "framesPerSecond": 26,
        "framesReceived": 63
      },
      "outbound": {
        "bitrateKbps": 3044.7,
        "bytesSent": 976728,
        "frameHeight": 1080,
        "frameWidth": 1920,
        "framesEncoded": 63,
        "framesPerSecond": 28,
        "framesSent": 63,
        "keyFramesEncoded": 1,
        "measuredFps": 22.25,
        "qualityLimitationReason": "none"
      },
      "targetMaxBitrate": 6000000
    },
    "settings": {
      "aspectRatio": 1.7777777777777777,
      "brightness": 128,
      "colorTemperature": 4600,
      "contrast": 128,
      "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
      "exposureMode": "continuous",
      "exposureTime": 166,
      "focusDistance": 60,
      "focusMode": "continuous",
      "frameRate": 30,
      "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
      "height": 1080,
      "resizeMode": "none",
      "saturation": 128,
      "sharpness": 128,
      "whiteBalanceMode": "continuous",
      "width": 1920
    }
  },
  "deviceCapabilities": {
    "aspectRatio": {
      "max": 1920,
      "min": 0.000925925925925926
    },
    "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
    "facingMode": [],
    "frameRate": {
      "max": 30,
      "min": 1
    },
    "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
    "height": {
      "max": 1080,
      "min": 1
    },
    "resizeMode": [
      "none",
      "crop-and-scale"
    ],
    "width": {
      "max": 1920,
      "min": 1
    }
  },
  "enumerateAfterPermission": [
    {
      "deviceId": "default",
      "groupId": "0405f76cff816627927d62b7bb7f4c09a358c5ba11f063b771423c1306ea3e46",
      "kind": "audioinput",
      "label": "Default"
    },
    {
      "deviceId": "b13d32e6f6164f5200da70fdfbb988ff45f897ac66c780564f92a37c90220640",
      "groupId": "2004bb691ebc93320036e600f841906e46037e73a11ec8d7a21e2b625f0a4c62",
      "kind": "audioinput",
      "label": "Ryzen HD Audio Controller Analog Stereo"
    },
    {
      "deviceId": "699db3a29f6bcbd621c2c59001b967715dd6431a639d96f8c7bb6f8e82fd18c6",
      "groupId": "0a90cab0b271b0b6916b9415c9d1af8ee517dfd2042ab5c91547cdf8a444c38b",
      "kind": "audioinput",
      "label": "Poly Blackwire 3320 Series Mono"
    },
    {
      "deviceId": "5727dc9534dbe74dc4f47b7e3239bfa2bdde5693584a6f7bd3662a015dca41aa",
      "groupId": "45300ee35852b669f794258b030f95d92392adc9a1b08d118d21818cefc5c3e6",
      "kind": "audioinput",
      "label": "C505e HD Webcam Mono"
    },
    {
      "deviceId": "49d8608c5729a348180a4823d8d234c154235e3e73df23fadec1a208054213ee",
      "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
      "kind": "audioinput",
      "label": "HD Pro Webcam C920 Analog Stereo"
    },
    {
      "deviceId": "dd80cb588b3063fd174e08ee538b2b9230892da132c2b8c1bb211f0683cd40d4",
      "groupId": "45300ee35852b669f794258b030f95d92392adc9a1b08d118d21818cefc5c3e6",
      "kind": "videoinput",
      "label": "C505e HD Webcam"
    },
    {
      "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
      "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
      "kind": "videoinput",
      "label": "HD Pro Webcam C920"
    },
    {
      "deviceId": "default",
      "groupId": "default",
      "kind": "audiooutput",
      "label": "Default"
    },
    {
      "deviceId": "0148d7c72bca9931882669318f1e80988b653a987a6bcda3720761413332ff3a",
      "groupId": "2004bb691ebc93320036e600f841906e46037e73a11ec8d7a21e2b625f0a4c62",
      "kind": "audiooutput",
      "label": "Ryzen HD Audio Controller Analog Stereo"
    },
    {
      "deviceId": "282242e16895c82996c6172deccbbd1c75d89615b097f7fed08cdc18924af197",
      "groupId": "0bdc216c147557ed436e38099435afe9e990fe705577d5efadd9869c17798b04",
      "kind": "audiooutput",
      "label": "ThinkPad Thunderbolt 4 Dock USB Audio Digital Stereo (IEC958)"
    },
    {
      "deviceId": "32a86ae6fc0d81b1546a86afca8f88c7206215da9841ed97042eb944b09ff594",
      "groupId": "0a90cab0b271b0b6916b9415c9d1af8ee517dfd2042ab5c91547cdf8a444c38b",
      "kind": "audiooutput",
      "label": "Poly Blackwire 3320 Series Analog Stereo"
    }
  ],
  "enumerateBeforePermission": [
    {
      "deviceId": "default",
      "groupId": "0405f76cff816627927d62b7bb7f4c09a358c5ba11f063b771423c1306ea3e46",
      "kind": "audioinput",
      "label": "Default"
    },
    {
      "deviceId": "b13d32e6f6164f5200da70fdfbb988ff45f897ac66c780564f92a37c90220640",
      "groupId": "2004bb691ebc93320036e600f841906e46037e73a11ec8d7a21e2b625f0a4c62",
      "kind": "audioinput",
      "label": "Ryzen HD Audio Controller Analog Stereo"
    },
    {
      "deviceId": "699db3a29f6bcbd621c2c59001b967715dd6431a639d96f8c7bb6f8e82fd18c6",
      "groupId": "0a90cab0b271b0b6916b9415c9d1af8ee517dfd2042ab5c91547cdf8a444c38b",
      "kind": "audioinput",
      "label": "Poly Blackwire 3320 Series Mono"
    },
    {
      "deviceId": "5727dc9534dbe74dc4f47b7e3239bfa2bdde5693584a6f7bd3662a015dca41aa",
      "groupId": "45300ee35852b669f794258b030f95d92392adc9a1b08d118d21818cefc5c3e6",
      "kind": "audioinput",
      "label": "C505e HD Webcam Mono"
    },
    {
      "deviceId": "49d8608c5729a348180a4823d8d234c154235e3e73df23fadec1a208054213ee",
      "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
      "kind": "audioinput",
      "label": "HD Pro Webcam C920 Analog Stereo"
    },
    {
      "deviceId": "dd80cb588b3063fd174e08ee538b2b9230892da132c2b8c1bb211f0683cd40d4",
      "groupId": "45300ee35852b669f794258b030f95d92392adc9a1b08d118d21818cefc5c3e6",
      "kind": "videoinput",
      "label": "C505e HD Webcam"
    },
    {
      "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
      "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
      "kind": "videoinput",
      "label": "HD Pro Webcam C920"
    },
    {
      "deviceId": "default",
      "groupId": "default",
      "kind": "audiooutput",
      "label": "Default"
    },
    {
      "deviceId": "0148d7c72bca9931882669318f1e80988b653a987a6bcda3720761413332ff3a",
      "groupId": "2004bb691ebc93320036e600f841906e46037e73a11ec8d7a21e2b625f0a4c62",
      "kind": "audiooutput",
      "label": "Ryzen HD Audio Controller Analog Stereo"
    },
    {
      "deviceId": "282242e16895c82996c6172deccbbd1c75d89615b097f7fed08cdc18924af197",
      "groupId": "0bdc216c147557ed436e38099435afe9e990fe705577d5efadd9869c17798b04",
      "kind": "audiooutput",
      "label": "ThinkPad Thunderbolt 4 Dock USB Audio Digital Stereo (IEC958)"
    },
    {
      "deviceId": "32a86ae6fc0d81b1546a86afca8f88c7206215da9841ed97042eb944b09ff594",
      "groupId": "0a90cab0b271b0b6916b9415c9d1af8ee517dfd2042ab5c91547cdf8a444c38b",
      "kind": "audiooutput",
      "label": "Poly Blackwire 3320 Series Analog Stereo"
    }
  ],
  "error": null,
  "interFrame": {
    "brightPatchVarianceMean": 12.4798,
    "compositorDtMsStddev": 9.422,
    "darkPatchVarianceMean": 4.4221,
    "dtMsMax": 34.2,
    "dtMsMean": 33.33,
    "dtMsMin": 32.4,
    "dtMsStddev": 0.457,
    "effectiveFps": 30,
    "framesMeasured": 70,
    "interFrameLumaVarianceMax": 11.0064,
    "interFrameLumaVarianceMean": 10.1302,
    "interFrameLumaVarianceMin": 9.2746,
    "zeroVarianceFrames": 0
  },
  "mode": "full",
  "modeTable": {
    "allResolved": true,
    "modes": [
      {
        "actualFrameRate": 30,
        "actualHeight": 1080,
        "actualWidth": 1920,
        "fps": 30,
        "height": 1080,
        "resolved": true,
        "videoHeight": 1080,
        "videoWidth": 1920,
        "width": 1920
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 1080,
        "actualWidth": 1920,
        "fps": 24,
        "height": 1080,
        "resolved": true,
        "videoHeight": 1080,
        "videoWidth": 1920,
        "width": 1920
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 1080,
        "actualWidth": 1920,
        "fps": 20,
        "height": 1080,
        "resolved": true,
        "videoHeight": 1080,
        "videoWidth": 1920,
        "width": 1920
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 1080,
        "actualWidth": 1920,
        "fps": 15,
        "height": 1080,
        "resolved": true,
        "videoHeight": 1080,
        "videoWidth": 1920,
        "width": 1920
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 720,
        "actualWidth": 1280,
        "fps": 30,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 1280,
        "width": 1280
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 720,
        "actualWidth": 1280,
        "fps": 24,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 1280,
        "width": 1280
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 720,
        "actualWidth": 1280,
        "fps": 20,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 1280,
        "width": 1280
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 720,
        "actualWidth": 1280,
        "fps": 15,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 1280,
        "width": 1280
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 720,
        "actualWidth": 960,
        "fps": 30,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 960,
        "width": 960
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 720,
        "actualWidth": 960,
        "fps": 24,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 960,
        "width": 960
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 720,
        "actualWidth": 960,
        "fps": 20,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 960,
        "width": 960
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 720,
        "actualWidth": 960,
        "fps": 15,
        "height": 720,
        "resolved": true,
        "videoHeight": 720,
        "videoWidth": 960,
        "width": 960
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 576,
        "actualWidth": 1024,
        "fps": 30,
        "height": 576,
        "resolved": true,
        "videoHeight": 576,
        "videoWidth": 1024,
        "width": 1024
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 576,
        "actualWidth": 1024,
        "fps": 24,
        "height": 576,
        "resolved": true,
        "videoHeight": 576,
        "videoWidth": 1024,
        "width": 1024
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 576,
        "actualWidth": 1024,
        "fps": 20,
        "height": 576,
        "resolved": true,
        "videoHeight": 576,
        "videoWidth": 1024,
        "width": 1024
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 576,
        "actualWidth": 1024,
        "fps": 15,
        "height": 576,
        "resolved": true,
        "videoHeight": 576,
        "videoWidth": 1024,
        "width": 1024
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 600,
        "actualWidth": 800,
        "fps": 30,
        "height": 600,
        "resolved": true,
        "videoHeight": 600,
        "videoWidth": 800,
        "width": 800
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 600,
        "actualWidth": 800,
        "fps": 24,
        "height": 600,
        "resolved": true,
        "videoHeight": 600,
        "videoWidth": 800,
        "width": 800
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 600,
        "actualWidth": 800,
        "fps": 20,
        "height": 600,
        "resolved": true,
        "videoHeight": 600,
        "videoWidth": 800,
        "width": 800
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 600,
        "actualWidth": 800,
        "fps": 15,
        "height": 600,
        "resolved": true,
        "videoHeight": 600,
        "videoWidth": 800,
        "width": 800
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 480,
        "actualWidth": 640,
        "fps": 30,
        "height": 480,
        "resolved": true,
        "videoHeight": 480,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 480,
        "actualWidth": 640,
        "fps": 24,
        "height": 480,
        "resolved": true,
        "videoHeight": 480,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 480,
        "actualWidth": 640,
        "fps": 20,
        "height": 480,
        "resolved": true,
        "videoHeight": 480,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 480,
        "actualWidth": 640,
        "fps": 15,
        "height": 480,
        "resolved": true,
        "videoHeight": 480,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 360,
        "actualWidth": 640,
        "fps": 30,
        "height": 360,
        "resolved": true,
        "videoHeight": 360,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 360,
        "actualWidth": 640,
        "fps": 24,
        "height": 360,
        "resolved": true,
        "videoHeight": 360,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 360,
        "actualWidth": 640,
        "fps": 20,
        "height": 360,
        "resolved": true,
        "videoHeight": 360,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 360,
        "actualWidth": 640,
        "fps": 15,
        "height": 360,
        "resolved": true,
        "videoHeight": 360,
        "videoWidth": 640,
        "width": 640
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 288,
        "actualWidth": 352,
        "fps": 30,
        "height": 288,
        "resolved": true,
        "videoHeight": 288,
        "videoWidth": 352,
        "width": 352
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 288,
        "actualWidth": 352,
        "fps": 24,
        "height": 288,
        "resolved": true,
        "videoHeight": 288,
        "videoWidth": 352,
        "width": 352
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 288,
        "actualWidth": 352,
        "fps": 20,
        "height": 288,
        "resolved": true,
        "videoHeight": 288,
        "videoWidth": 352,
        "width": 352
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 288,
        "actualWidth": 352,
        "fps": 15,
        "height": 288,
        "resolved": true,
        "videoHeight": 288,
        "videoWidth": 352,
        "width": 352
      },
      {
        "actualFrameRate": 30,
        "actualHeight": 240,
        "actualWidth": 320,
        "fps": 30,
        "height": 240,
        "resolved": true,
        "videoHeight": 240,
        "videoWidth": 320,
        "width": 320
      },
      {
        "actualFrameRate": 24,
        "actualHeight": 240,
        "actualWidth": 320,
        "fps": 24,
        "height": 240,
        "resolved": true,
        "videoHeight": 240,
        "videoWidth": 320,
        "width": 320
      },
      {
        "actualFrameRate": 20,
        "actualHeight": 240,
        "actualWidth": 320,
        "fps": 20,
        "height": 240,
        "resolved": true,
        "videoHeight": 240,
        "videoWidth": 320,
        "width": 320
      },
      {
        "actualFrameRate": 15,
        "actualHeight": 240,
        "actualWidth": 320,
        "fps": 15,
        "height": 240,
        "resolved": true,
        "videoHeight": 240,
        "videoWidth": 320,
        "width": 320
      }
    ],
    "resolvedCount": 36,
    "totalTested": 36,
    "unsupportedModeRejected": true
  },
  "rtcStats": {
    "degradationPreference": "maintain-resolution",
    "encodedAt1080p": true,
    "inbound": {
      "bytesReceived": 1267923,
      "frameHeight": 1080,
      "frameWidth": 1920,
      "framesDecoded": 92,
      "framesDropped": 0,
      "framesPerSecond": 30,
      "framesReceived": 93
    },
    "outbound": {
      "bitrateKbps": 3507,
      "bytesSent": 1267923,
      "frameHeight": 1080,
      "frameWidth": 1920,
      "framesEncoded": 93,
      "framesPerSecond": 30,
      "framesSent": 93,
      "keyFramesEncoded": 1,
      "measuredFps": 29.99,
      "qualityLimitationReason": "none"
    },
    "targetMaxBitrate": 6000000
  },
  "settings": {
    "aspectRatio": 1.7777777777777777,
    "brightness": 128,
    "colorTemperature": 4600,
    "contrast": 128,
    "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
    "exposureMode": "continuous",
    "exposureTime": 166,
    "focusDistance": 60,
    "focusMode": "continuous",
    "frameRate": 30,
    "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
    "height": 1080,
    "resizeMode": "none",
    "saturation": 128,
    "sharpness": 128,
    "whiteBalanceMode": "continuous",
    "width": 1920
  },
  "sharedGroupIdAudioInputs": [
    {
      "deviceId": "49d8608c5729a348180a4823d8d234c154235e3e73df23fadec1a208054213ee",
      "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
      "label": "HD Pro Webcam C920 Analog Stereo"
    }
  ],
  "targetDevice": {
    "deviceId": "40cee498a026687db917afe2be0f803370a52dcb2560d55a13bcdd33641e84cf",
    "groupId": "1ed85bc4d86c42df38313ce68628bb6572c126ffd20a5d1f6886a9dfb6e10da1",
    "kind": "videoinput",
    "label": "HD Pro Webcam C920"
  },
  "timestamp": "2026-12-02T07:09:16.117Z"
}
```

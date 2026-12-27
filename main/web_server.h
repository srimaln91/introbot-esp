#ifndef WEB_SERVER_H
#define WEB_SERVER_H

// Starts the HTTP server on port 80: serves the control UI at "/" and a
// WebSocket at "/ws". Call after wifi_prov_start() and after all modes are
// registered with the mode manager.
//
// WebSocket protocol (text frames):
//   client -> robot   "d <f|b|l|r|s> <speed 0-100>"   drive (manual mode only)
//                     "m <mode name>"                 switch mode
//                     "?"                             request status
//   robot -> client   status JSON, sent on "?", after a mode switch, and
//                     to every client every 200 ms:
//     {"mode":"autonomous",          active mode
//      "action":"forward",           what the active mode is doing
//      "servo":90,                   commanded servo angle (0 right, 180 left)
//      "dist":38.3,                  last reading in cm, null if none/invalid
//      "dist_angle":90,              servo angle of that reading
//      "sensor":"ok",                ok | out_of_range | no_response | none
//      "age_ms":120,                 age of that reading, -1 if never
//      "scan":{"l":10.4,"r":85.6,"age_ms":4000} or null
//      "threshold":50}               autonomous obstacle distance, cm
void web_server_start(void);

#endif

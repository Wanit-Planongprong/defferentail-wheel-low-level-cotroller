#include "VariableWeb.h"
#include <cstring>

static char hexToDec(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return 0;
}

VariableWebServer::VariableWebServer(uint16_t port)
    : _server(port) {
}

void VariableWebServer::begin() {
    _server.begin();
    Serial.printf("[WEB] HTTP server listening on port %u\n", _server.port());
}

void VariableWebServer::update() {
    qindesign::network::EthernetClient client = _server.accept();
    if (!client) {
        return;
    }

    handleClient(client);
    client.stop();
}

bool VariableWebServer::addFloatVariable(const char* name, float* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }

    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::Float;
    _bindings[_bindingCount].floatValue = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addInt8Variable(const char* name, int8_t* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::Int8;
    _bindings[_bindingCount].int8Value = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addUInt8Variable(const char* name, uint8_t* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::UInt8;
    _bindings[_bindingCount].uint8Value = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addInt16Variable(const char* name, int16_t* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::Int16;
    _bindings[_bindingCount].int16Value = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addUInt16Variable(const char* name, uint16_t* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::UInt16;
    _bindings[_bindingCount].uint16Value = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addInt32Variable(const char* name, int32_t* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::Int32;
    _bindings[_bindingCount].int32Value = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addUInt32Variable(const char* name, uint32_t* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::UInt32;
    _bindings[_bindingCount].uint32Value = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::addBoolVariable(const char* name, bool* value, bool writable) {
    if (_bindingCount >= kMaxVariables || name == nullptr || value == nullptr) {
        return false;
    }
    _bindings[_bindingCount].name = name;
    _bindings[_bindingCount].type = ValueType::Bool;
    _bindings[_bindingCount].boolValue = value;
    _bindings[_bindingCount].writable = writable;
    _bindingCount++;
    return true;
}

bool VariableWebServer::setValue(const char* name, float value) {
    VariableBinding* binding = const_cast<VariableBinding*>(findBinding(name));
    if (binding == nullptr || !binding->writable) {
        return false;
    }

    switch (binding->type) {
        case ValueType::Float:
            if (binding->floatValue != nullptr) { *binding->floatValue = value; return true; }
            break;
        case ValueType::Int8:
            if (binding->int8Value != nullptr) { *binding->int8Value = static_cast<int8_t>(value); return true; }
            break;
        case ValueType::UInt8:
            if (binding->uint8Value != nullptr) { *binding->uint8Value = static_cast<uint8_t>(value); return true; }
            break;
        case ValueType::Int16:
            if (binding->int16Value != nullptr) { *binding->int16Value = static_cast<int16_t>(value); return true; }
            break;
        case ValueType::UInt16:
            if (binding->uint16Value != nullptr) { *binding->uint16Value = static_cast<uint16_t>(value); return true; }
            break;
        case ValueType::Int32:
            if (binding->int32Value != nullptr) { *binding->int32Value = static_cast<int32_t>(value); return true; }
            break;
        case ValueType::UInt32:
            if (binding->uint32Value != nullptr) { *binding->uint32Value = static_cast<uint32_t>(value); return true; }
            break;
        case ValueType::Bool:
            if (binding->boolValue != nullptr) { *binding->boolValue = (value != 0.0f); return true; }
            break;
    }
    return false;
}

bool VariableWebServer::getValue(const char* name, float& value) const {
    const VariableBinding* binding = findBinding(name);
    if (binding == nullptr) {
        return false;
    }

    switch (binding->type) {
        case ValueType::Float:
            if (binding->floatValue != nullptr) { value = *(binding->floatValue); return true; }
            break;
        case ValueType::Int8:
            if (binding->int8Value != nullptr) { value = static_cast<float>(*(binding->int8Value)); return true; }
            break;
        case ValueType::UInt8:
            if (binding->uint8Value != nullptr) { value = static_cast<float>(*(binding->uint8Value)); return true; }
            break;
        case ValueType::Int16:
            if (binding->int16Value != nullptr) { value = static_cast<float>(*(binding->int16Value)); return true; }
            break;
        case ValueType::UInt16:
            if (binding->uint16Value != nullptr) { value = static_cast<float>(*(binding->uint16Value)); return true; }
            break;
        case ValueType::Int32:
            if (binding->int32Value != nullptr) { value = static_cast<float>(*(binding->int32Value)); return true; }
            break;
        case ValueType::UInt32:
            if (binding->uint32Value != nullptr) { value = static_cast<float>(*(binding->uint32Value)); return true; }
            break;
        case ValueType::Bool:
            if (binding->boolValue != nullptr) { value = *(binding->boolValue) ? 1.0f : 0.0f; return true; }
            break;
    }
    return false;
}

void VariableWebServer::handleClient(qindesign::network::EthernetClient client) {
    String requestLine;
    String method;
    String path;
    String body;
    bool hasBody = false;

    while (client.connected() && client.available() == 0) {
        delay(1);
    }

    while (client.connected() && client.available()) {
        String line = client.readStringUntil('\n');
        line.trim();

        if (line.length() == 0) {
            break;
        }

        if (requestLine.length() == 0) {
            requestLine = line;
            int firstSpace = requestLine.indexOf(' ');
            int secondSpace = requestLine.indexOf(' ', firstSpace + 1);
            if (firstSpace >= 0 && secondSpace > firstSpace) {
                method = requestLine.substring(0, firstSpace);
                path = requestLine.substring(firstSpace + 1, secondSpace);
            }
        } else if (line.startsWith("Content-Length:")) {
            int len = line.substring(line.indexOf(':') + 1).toInt();
            if (len > 0) {
                hasBody = true;
                body.reserve(len);
            }
        }
    }

    if (hasBody) {
        while (client.available() < 1 && client.connected()) {
            delay(1);
        }
        while (client.available() && body.length() < 512) {
            char c = client.read();
            body += c;
        }
    }

    if (method == "POST") {
        parseFormData(body);
    }

    if (path.startsWith("/api")) {
        sendResponse(client, buildJson(), "application/json");
    } else {
        sendResponse(client, buildHtml(), "text/html");
    }
}

void VariableWebServer::sendResponse(qindesign::network::EthernetClient& client, const String& body, const String& contentType) {
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: " + contentType);
    client.println("Connection: close");
    client.print("Content-Length: ");
    client.println(body.length());
    client.println();
    client.print(body);
}

String VariableWebServer::buildJson() const {
    String out = "{\"variables\":[";
    for (uint8_t i = 0; i < _bindingCount; ++i) {
        if (i) {
            out += ",";
        }
        out += "{\"name\":\"";
        out += _bindings[i].name;
        out += "\",\"value\":";
        out += formatValue(_bindings[i]);
        out += ",\"type\":\"";
        switch (_bindings[i].type) {
            case ValueType::Float: out += "float"; break;
            case ValueType::Int8: out += "int8"; break;
            case ValueType::UInt8: out += "uint8"; break;
            case ValueType::Int16: out += "int16"; break;
            case ValueType::UInt16: out += "uint16"; break;
            case ValueType::Int32: out += "int32"; break;
            case ValueType::UInt32: out += "uint32"; break;
            case ValueType::Bool: out += "bool"; break;
        }
        out += "\",\"writable\":";
        out += _bindings[i].writable ? "true" : "false";
        out += "}";
    }
    out += "]}";
    return out;
}

String VariableWebServer::buildHtml() const {
    String html = "<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Variable Web</title><style>body{font-family:Arial,sans-serif;margin:2rem;background:#111;color:#eee}form{display:grid;gap:10px;max-width:760px}.row{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:8px 10px;border:1px solid #333;border-radius:8px;background:#1b1b1b}.name{font-weight:600;min-width:180px}.value{display:flex;align-items:center;gap:8px}input[type=text],input[type=number]{padding:6px;border-radius:4px;border:1px solid #666;background:#222;color:#fff;min-width:140px}input[type=checkbox]{width:18px;height:18px}button{padding:8px 12px;border:none;border-radius:4px;background:#4caf50;color:white;cursor:pointer}.read{color:#8bc34a;font-family:monospace}.muted{color:#888;font-size:0.9em}</style><script>function updateValues(){fetch('/api').then(r=>r.json()).then(data=>{data.variables.forEach(v=>{let el=document.querySelector('[data-name=\"'+v.name+'\"]');if(el){let val=v.value;if(v.type==='float')val=parseFloat(val).toFixed(6);else if(v.type&&(v.type.includes('int')||v.type==='bool'))val=parseInt(val);if(el.tagName==='SPAN'){el.textContent=val;}else if(el.type==='checkbox'){el.checked=(v.value!==0);}else{el.value=val;}}});}).catch(e=>console.error('Fetch error:',e));}setInterval(updateValues,1500);window.addEventListener('load',()=>setTimeout(updateValues,500));</script></head><body><h1>Variable Web Control</h1><p class='muted'>Read and update runtime variables.</p><form method='post' action='/'>";

    for (uint8_t i = 0; i < _bindingCount; ++i) {
        float value = 0.0f;
        getValue(_bindings[i].name, value);
        html += "<div class='row'><div class='name'>";
        html += _bindings[i].name;
        html += "</div><div class='value'>";

        if (_bindings[i].type == ValueType::Bool) {
            html += "<input type='checkbox' data-name='";
            html += _bindings[i].name;
            html += "' name='";
            html += _bindings[i].name;
            html += "' value='1'";
            if (value != 0.0f) {
                html += " checked";
            }
            if (!_bindings[i].writable) {
                html += " disabled";
            }
            html += ">";
        } else if (_bindings[i].writable) {
            html += "<input type='text' data-name='";
            html += _bindings[i].name;
            html += "' name='";
            html += _bindings[i].name;
            html += "' value='";
            html += formatValue(_bindings[i]);
            html += "' />";
        } else {
            html += "<span class='read' data-name='";
            html += _bindings[i].name;
            html += "'>";
            html += formatValue(_bindings[i]);
            html += "</span>";
        }

        html += "</div></div>";
    }

    html += "<br/><button type='submit'>Update</button></form><hr/><p><a href='/api'>View JSON</a></p></body></html>";
    return html;
}

bool VariableWebServer::parseFormData(const String& body) {
    if (body.length() == 0) {
        return false;
    }

    size_t start = 0;
    while (start < body.length()) {
        int sep = body.indexOf('&', (int)start);
        String pair = (sep < 0) ? body.substring(start) : body.substring(start, sep);
        int eq = pair.indexOf('=');
        if (eq >= 0) {
            String key = urlDecode(pair.substring(0, eq));
            String value = urlDecode(pair.substring(eq + 1));
            float parsed = value.toFloat();
            setValue(key.c_str(), parsed);
        }
        if (sep < 0) {
            break;
        }
        start = sep + 1;
    }
    return true;
}

String VariableWebServer::urlDecode(const String& input) const {
    String output;
    output.reserve(input.length());
    for (size_t i = 0; i < input.length(); ++i) {
        char c = input[i];
        if (c == '+') {
            output += ' ';
        } else if (c == '%' && i + 2 < input.length()) {
            char hi = input[i + 1];
            char lo = input[i + 2];
            char decoded = (char)((hexToDec(hi) << 4) | hexToDec(lo));
            output += decoded;
            i += 2;
        } else {
            output += c;
        }
    }
    return output;
}

String VariableWebServer::formatValue(const VariableBinding& binding) const {
    float val = 0.0f;
    getValue(binding.name, val);
    
    switch (binding.type) {
        case ValueType::Float:
            return String(val, 6);
        case ValueType::Int8:
        case ValueType::Int16:
        case ValueType::Int32:
            return String((int32_t)val);
        case ValueType::UInt8:
        case ValueType::UInt16:
        case ValueType::UInt32:
            return String((uint32_t)val);
        case ValueType::Bool:
            return String((int)val);
        default:
            return String(val);
    }
}

const VariableWebServer::VariableBinding* VariableWebServer::findBinding(const char* name) const {
    for (uint8_t i = 0; i < _bindingCount; ++i) {
        if (strcmp(_bindings[i].name, name) == 0) {
            return &_bindings[i];
        }
    }
    return nullptr;
}

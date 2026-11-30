#include "hypermotor/io.hpp"
#include "hypermotor/diagrams.hpp"
#include "hypermotor/units.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace hypermotor {

namespace {

// ============================================================================
// Minimal Dependency-Free JSON Value & Recursive-Descent Parser
// ============================================================================
struct JsonVal {
    enum class Kind { Null, Bool, Number, String, Array, Object };
    Kind kind = Kind::Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JsonVal> arr;
    std::vector<std::pair<std::string, JsonVal>> obj; // preserves insertion order

    const JsonVal* get(const std::string& key) const {
        if (kind != Kind::Object) return nullptr;
        for (const auto& kv : obj) {
            if (kv.first == key) return &kv.second;
        }
        return nullptr;
    }

    double getDouble(const std::string& key, double def) const {
        const auto* v = get(key);
        if (!v) return def;
        if (v->kind == Kind::Number) return v->num;
        if (v->kind == Kind::Bool) return v->b ? 1.0 : 0.0;
        return def;
    }

    int getInt(const std::string& key, int def) const {
        const auto* v = get(key);
        if (!v) return def;
        if (v->kind == Kind::Number) return static_cast<int>(std::llround(v->num));
        return def;
    }

    bool getBool(const std::string& key, bool def) const {
        const auto* v = get(key);
        if (!v) return def;
        if (v->kind == Kind::Bool) return v->b;
        if (v->kind == Kind::Number) return v->num != 0.0;
        return def;
    }

    std::string getString(const std::string& key, const std::string& def) const {
        const auto* v = get(key);
        if (!v || v->kind != Kind::String) return def;
        return v->str;
    }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& src) : s_(src) {}

    bool parse(JsonVal& out, std::string& err) {
        skipWs();
        if (!parseValue(out, err)) return false;
        skipWs();
        if (pos_ != s_.size()) {
            err = "Unexpected trailing characters at byte " + std::to_string(pos_);
            return false;
        }
        return true;
    }

private:
    const std::string& s_;
    size_t pos_ = 0;

    void skipWs() {
        while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) {
            ++pos_;
        }
    }

    bool parseValue(JsonVal& out, std::string& err) {
        skipWs();
        if (pos_ >= s_.size()) {
            err = "Unexpected end of JSON input";
            return false;
        }
        char c = s_[pos_];
        if (c == '{') return parseObject(out, err);
        if (c == '[') return parseArray(out, err);
        if (c == '"') {
            out = JsonVal{};
            out.kind = JsonVal::Kind::String;
            return parseString(out.str, err);
        }
        if (c == 't' && s_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            out = JsonVal{};
            out.kind = JsonVal::Kind::Bool;
            out.b = true;
            return true;
        }
        if (c == 'f' && s_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            out = JsonVal{};
            out.kind = JsonVal::Kind::Bool;
            out.b = false;
            return true;
        }
        if (c == 'n' && s_.compare(pos_, 4, "null") == 0) {
            pos_ += 4;
            out = JsonVal{};
            out.kind = JsonVal::Kind::Null;
            return true;
        }
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
            return parseNumber(out, err);
        }
        err = std::string("Unexpected character '") + c + "' at byte " + std::to_string(pos_);
        return false;
    }

    bool parseString(std::string& out, std::string& err) {
        if (s_[pos_] != '"') { err = "Expected '\"'"; return false; }
        ++pos_;
        out.clear();
        while (pos_ < s_.size()) {
            char c = s_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= s_.size()) { err = "Unterminated escape"; return false; }
                char e = s_[pos_++];
                switch (e) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > s_.size()) { err = "Invalid \\u escape"; return false; }
                        unsigned int cp = 0;
                        for (int i = 0; i < 4; ++i) {
                            char h = s_[pos_++];
                            cp <<= 4;
                            if (h >= '0' && h <= '9') cp |= (h - '0');
                            else if (h >= 'a' && h <= 'f') cp |= (h - 'a' + 10);
                            else if (h >= 'A' && h <= 'F') cp |= (h - 'A' + 10);
                            else { err = "Invalid hex digit in \\u"; return false; }
                        }
                        if (cp < 0x80) out.push_back(static_cast<char>(cp));
                        else out.push_back('?');
                        break;
                    }
                    default: err = "Unknown escape sequence"; return false;
                }
            } else {
                out.push_back(c);
            }
        }
        err = "Unterminated string literal";
        return false;
    }

    bool parseNumber(JsonVal& out, std::string& err) {
        size_t start = pos_;
        if (s_[pos_] == '-') ++pos_;
        while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_]))) ++pos_;
        if (pos_ < s_.size() && s_[pos_] == '.') {
            ++pos_;
            while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_]))) ++pos_;
        }
        if (pos_ < s_.size() && (s_[pos_] == 'e' || s_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < s_.size() && (s_[pos_] == '+' || s_[pos_] == '-')) ++pos_;
            while (pos_ < s_.size() && std::isdigit(static_cast<unsigned char>(s_[pos_]))) ++pos_;
        }
        std::string sub = s_.substr(start, pos_ - start);
        char* endPtr = nullptr;
        double val = std::strtod(sub.c_str(), &endPtr);
        if (endPtr != sub.c_str() + sub.size() || !std::isfinite(val)) {
            err = "Invalid number: " + sub;
            return false;
        }
        out = JsonVal{};
        out.kind = JsonVal::Kind::Number;
        out.num = val;
        return true;
    }

    bool parseArray(JsonVal& out, std::string& err) {
        ++pos_; // '['
        out = JsonVal{};
        out.kind = JsonVal::Kind::Array;
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == ']') { ++pos_; return true; }
        while (true) {
            JsonVal elem;
            if (!parseValue(elem, err)) return false;
            out.arr.push_back(std::move(elem));
            skipWs();
            if (pos_ >= s_.size()) { err = "Unterminated array"; return false; }
            if (s_[pos_] == ']') { ++pos_; return true; }
            if (s_[pos_] != ',') { err = "Expected ',' or ']' in array"; return false; }
            ++pos_;
        }
    }

    bool parseObject(JsonVal& out, std::string& err) {
        ++pos_; // '{'
        out = JsonVal{};
        out.kind = JsonVal::Kind::Object;
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == '}') { ++pos_; return true; }
        while (true) {
            skipWs();
            if (pos_ >= s_.size() || s_[pos_] != '"') { err = "Expected object key string"; return false; }
            std::string key;
            if (!parseString(key, err)) return false;
            skipWs();
            if (pos_ >= s_.size() || s_[pos_] != ':') { err = "Expected ':' after key"; return false; }
            ++pos_;
            JsonVal val;
            if (!parseValue(val, err)) return false;
            out.obj.emplace_back(std::move(key), std::move(val));
            skipWs();
            if (pos_ >= s_.size()) { err = "Unterminated object"; return false; }
            if (s_[pos_] == '}') { ++pos_; return true; }
            if (s_[pos_] != ',') { err = "Expected ',' or '}' in object"; return false; }
            ++pos_;
        }
    }
};

std::string jsonEscape(const std::string& s) {
    std::string out = "\"";
    for (char c : s) {
        switch (c) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:   out.push_back(c); break;
        }
    }
    out += "\"";
    return out;
}

std::string jsonNum(double v) {
    if (!std::isfinite(v)) return "0.0";
    std::ostringstream oss;
    oss << std::setprecision(12) << v;
    return oss.str();
}

std::string toLowerStr(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string trimStr(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    size_t b = s.size();
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}

std::string unquoteYaml(const std::string& s) {
    std::string t = trimStr(s);
    if (t.size() >= 2 && ((t.front() == '"' && t.back() == '"') || (t.front() == '\'' && t.back() == '\''))) {
        return t.substr(1, t.size() - 2);
    }
    return t;
}

std::string stripYamlComment(const std::string& line) {
    bool inSingle = false, inDouble = false;
    for (size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (c == '\'' && !inDouble) inSingle = !inSingle;
        else if (c == '"' && !inSingle) inDouble = !inDouble;
        else if (c == '#' && !inSingle && !inDouble) {
            if (i == 0 || line[i - 1] == ' ' || line[i - 1] == '\t') {
                return line.substr(0, i);
            }
        }
    }
    return line;
}

GrainType parseGrainTypeFlexible(const std::string& raw) {
    std::string k = toLowerStr(trimStr(raw));
    if (k == "bates") return GrainType::BATES;
    if (k == "finocyl") return GrainType::Finocyl;
    if (k == "star" || k == "star grain") return GrainType::Star;
    if (k == "moonburner" || k == "moon burner" || k == "moon_burner") return GrainType::MoonBurner;
    if (k == "cgrain" || k == "c grain" || k == "c-grain") return GrainType::CGrain;
    if (k == "dgrain" || k == "d grain" || k == "d-grain") return GrainType::DGrain;
    if (k == "xcore" || k == "x core" || k == "x-core") return GrainType::XCore;
    if (k == "rodtube" || k == "rod and tube" || k == "rod & tube" || k == "rod_tube") return GrainType::RodTube;
    if (k == "conical") return GrainType::Conical;
    if (k == "endburner" || k == "end burner" || k == "end_burner") return GrainType::EndBurner;
    if (k == "wagonwheel" || k == "wagon wheel" || k == "wagon_wheel") return GrainType::WagonWheel;
    return grainTypeFromString(raw);
}

std::string grainTypeToOpenMotorRIC(GrainType t) {
    switch (t) {
        case GrainType::BATES:      return "BATES";
        case GrainType::Finocyl:    return "Finocyl";
        case GrainType::Star:       return "Star Grain";
        case GrainType::MoonBurner: return "Moon Burner";
        case GrainType::CGrain:     return "C Grain";
        case GrainType::DGrain:     return "D Grain";
        case GrainType::XCore:      return "X Core";
        case GrainType::RodTube:    return "Rod and Tube";
        case GrainType::Conical:    return "Conical";
        case GrainType::EndBurner:  return "End Burner";
        case GrainType::WagonWheel: return "Wagon Wheel";
    }
    return "BATES";
}

bool parseBoolFlexible(const std::string& raw, bool def = false) {
    std::string k = toLowerStr(unquoteYaml(raw));
    if (k == "true" || k == "yes" || k == "1") return true;
    if (k == "false" || k == "no" || k == "0") return false;
    return def;
}

double parseDoubleFlexible(const std::string& raw, double def = 0.0) {
    std::string t = unquoteYaml(raw);
    if (t.empty()) return def;
    char* end = nullptr;
    double v = std::strtod(t.c_str(), &end);
    if (end == t.c_str() || !std::isfinite(v)) return def;
    return v;
}

int parseIntFlexible(const std::string& raw, int def = 0) {
    return static_cast<int>(std::llround(parseDoubleFlexible(raw, static_cast<double>(def))));
}

// ============================================================================
// Lightweight Indentation-Aware YAML Subset Tree for OpenMotor .ric
// ============================================================================
struct YamlNode {
    enum class Kind { Scalar, Map, List };
    Kind kind = Kind::Scalar;
    std::string scalar;
    std::vector<std::pair<std::string, YamlNode>> mapItems;
    std::vector<YamlNode> listItems;

    const YamlNode* get(const std::string& key) const {
        if (kind != Kind::Map) return nullptr;
        for (const auto& kv : mapItems) {
            if (kv.first == key) return &kv.second;
        }
        return nullptr;
    }

    std::string getStr(const std::string& key, const std::string& def) const {
        const auto* n = get(key);
        if (!n || n->kind != Kind::Scalar) return def;
        return unquoteYaml(n->scalar);
    }

    double getDbl(const std::string& key, double def) const {
        const auto* n = get(key);
        if (!n || n->kind != Kind::Scalar) return def;
        return parseDoubleFlexible(n->scalar, def);
    }

    int getInt(const std::string& key, int def) const {
        const auto* n = get(key);
        if (!n || n->kind != Kind::Scalar) return def;
        return parseIntFlexible(n->scalar, def);
    }

    bool getBool(const std::string& key, bool def) const {
        const auto* n = get(key);
        if (!n || n->kind != Kind::Scalar) return def;
        return parseBoolFlexible(n->scalar, def);
    }
};

struct YamlLine {
    int indent = 0;
    bool isListItem = false;
    std::string text; // after stripping leading spaces and optional "- "
};

bool splitYamlKeyVal(const std::string& text, std::string& key, std::string& val) {
    bool inS = false, inD = false;
    for (size_t i = 0; i < text.size(); ++i) {
        char c = text[i];
        if (c == '\'' && !inD) inS = !inS;
        else if (c == '"' && !inS) inD = !inD;
        else if (c == ':' && !inS && !inD) {
            if (i + 1 == text.size() || text[i + 1] == ' ' || text[i + 1] == '\t') {
                key = unquoteYaml(text.substr(0, i));
                val = trimStr(text.substr(i + 1));
                return true;
            }
        }
    }
    return false;
}

YamlNode parseYamlBlock(const std::vector<YamlLine>& lines, size_t& idx, int minIndent, bool expectList) {
    YamlNode node;
    node.kind = expectList ? YamlNode::Kind::List : YamlNode::Kind::Map;

    while (idx < lines.size()) {
        const auto& ln = lines[idx];
        if (ln.indent < minIndent) break;

        if (expectList) {
            if (!ln.isListItem || ln.indent > minIndent) {
                if (!ln.isListItem && ln.indent <= minIndent) break;
                if (!ln.isListItem) break;
            }
            if (ln.indent != minIndent) {
                if (ln.indent < minIndent) break;
            }
            // Start of a list item
            int itemIndent = ln.indent;
            std::string firstText = ln.text;
            ++idx;

            std::string k, v;
            if (firstText.empty()) {
                // Nested block under "- "
                if (idx < lines.size() && lines[idx].indent > itemIndent) {
                    node.listItems.push_back(parseYamlBlock(lines, idx, lines[idx].indent, lines[idx].isListItem));
                } else {
                    node.listItems.push_back(YamlNode{});
                }
            } else if (splitYamlKeyVal(firstText, k, v)) {
                // Map item starting on the "- key: val" line
                YamlNode itemMap;
                itemMap.kind = YamlNode::Kind::Map;
                int subIndent = itemIndent + 2; // standard YAML alignment after "- "
                if (v.empty()) {
                    if (idx < lines.size() && lines[idx].indent > itemIndent) {
                        bool childList = lines[idx].isListItem;
                        itemMap.mapItems.emplace_back(k, parseYamlBlock(lines, idx, lines[idx].indent, childList));
                    } else {
                        itemMap.mapItems.emplace_back(k, YamlNode{});
                    }
                } else {
                    YamlNode sc;
                    sc.kind = YamlNode::Kind::Scalar;
                    sc.scalar = v;
                    itemMap.mapItems.emplace_back(k, std::move(sc));
                }
                // Consume sibling keys of this list-map item (indented >= subIndent, not a new list item at itemIndent)
                while (idx < lines.size()) {
                    if (lines[idx].indent < subIndent) break;
                    if (lines[idx].isListItem && lines[idx].indent <= itemIndent) break;
                    std::string sk, sv;
                    if (!splitYamlKeyVal(lines[idx].text, sk, sv)) { ++idx; continue; }
                    int keyIndent = lines[idx].indent;
                    ++idx;
                    if (sv.empty()) {
                        if (idx < lines.size() && (lines[idx].indent > keyIndent || (lines[idx].isListItem && lines[idx].indent >= keyIndent))) {
                            bool childList = lines[idx].isListItem;
                            itemMap.mapItems.emplace_back(sk, parseYamlBlock(lines, idx, lines[idx].indent, childList));
                        } else {
                            itemMap.mapItems.emplace_back(sk, YamlNode{});
                        }
                    } else {
                        YamlNode sc;
                        sc.kind = YamlNode::Kind::Scalar;
                        sc.scalar = sv;
                        itemMap.mapItems.emplace_back(sk, std::move(sc));
                    }
                }
                node.listItems.push_back(std::move(itemMap));
            } else {
                YamlNode sc;
                sc.kind = YamlNode::Kind::Scalar;
                sc.scalar = firstText;
                node.listItems.push_back(std::move(sc));
            }
        } else {
            if (ln.isListItem) break;
            if (ln.indent != minIndent) {
                if (ln.indent < minIndent) break;
            }
            std::string k, v;
            if (!splitYamlKeyVal(ln.text, k, v)) { ++idx; continue; }
            int keyIndent = ln.indent;
            ++idx;
            if (v.empty()) {
                if (idx < lines.size() && (lines[idx].indent > keyIndent || (lines[idx].isListItem && lines[idx].indent >= keyIndent))) {
                    bool childList = lines[idx].isListItem;
                    node.mapItems.emplace_back(k, parseYamlBlock(lines, idx, lines[idx].indent, childList));
                } else {
                    YamlNode emptyNode;
                    emptyNode.kind = YamlNode::Kind::Map;
                    node.mapItems.emplace_back(k, std::move(emptyNode));
                }
            } else {
                YamlNode sc;
                sc.kind = YamlNode::Kind::Scalar;
                sc.scalar = v;
                node.mapItems.emplace_back(k, std::move(sc));
            }
        }
    }
    return node;
}

bool parseYamlDocument(const std::string& content, YamlNode& root) {
    std::vector<YamlLine> lines;
    std::istringstream iss(content);
    std::string raw;
    while (std::getline(iss, raw)) {
        std::string cleaned = stripYamlComment(raw);
        std::string trimmed = trimStr(cleaned);
        if (trimmed.empty() || trimmed == "---" || trimmed == "...") continue;

        int indent = 0;
        while (indent < static_cast<int>(cleaned.size()) && cleaned[indent] == ' ') ++indent;
        std::string rest = trimStr(cleaned.substr(indent));
        YamlLine yl;
        yl.indent = indent;
        if (rest == "-" || (rest.size() >= 2 && rest[0] == '-' && (rest[1] == ' ' || rest[1] == '\t'))) {
            yl.isListItem = true;
            yl.text = (rest.size() > 1) ? trimStr(rest.substr(1)) : "";
        } else {
            yl.isListItem = false;
            yl.text = rest;
        }
        lines.push_back(std::move(yl));
    }
    if (lines.empty()) return false;
    size_t idx = 0;
    root = parseYamlBlock(lines, idx, lines[0].indent, lines[0].isListItem);
    return true;
}

bool readAllText(const std::string& path, std::string& out, std::string* errOut) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        if (errOut) *errOut = "Cannot open file: " + path;
        return false;
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out = oss.str();
    return true;
}

} // namespace

// ============================================================================
// Native HyperMotor JSON Serializer & Parser
// ============================================================================
bool saveMotorJSON(const Motor& motor, const std::string& path) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) return false;

    ofs << "{\n";
    ofs << "  \"format\": \"hypermotor-v1\",\n";
    ofs << "  \"name\": " << jsonEscape(motor.name) << ",\n";

    // Propellant
    ofs << "  \"propellant\": {\n";
    ofs << "    \"name\": " << jsonEscape(motor.propellant.name) << ",\n";
    ofs << "    \"density\": " << jsonNum(motor.propellant.density) << ",\n";
    ofs << "    \"tempSensitivitySigmaP\": " << jsonNum(motor.propellant.tempSensitivitySigmaP) << ",\n";
    ofs << "    \"refTempK\": " << jsonNum(motor.propellant.refTempK) << ",\n";
    ofs << "    \"tabs\": [\n";
    for (size_t i = 0; i < motor.propellant.tabs.size(); ++i) {
        const auto& t = motor.propellant.tabs[i];
        ofs << "      {\n";
        ofs << "        \"minPressure\": " << jsonNum(t.minPressure) << ",\n";
        ofs << "        \"maxPressure\": " << jsonNum(t.maxPressure) << ",\n";
        ofs << "        \"a\": " << jsonNum(t.a) << ",\n";
        ofs << "        \"n\": " << jsonNum(t.n) << ",\n";
        ofs << "        \"k\": " << jsonNum(t.k) << ",\n";
        ofs << "        \"t\": " << jsonNum(t.t) << ",\n";
        ofs << "        \"m\": " << jsonNum(t.m) << "\n";
        ofs << "      }" << (i + 1 < motor.propellant.tabs.size() ? "," : "") << "\n";
    }
    ofs << "    ]\n";
    ofs << "  },\n";

    // Nozzle
    ofs << "  \"nozzle\": {\n";
    ofs << "    \"throat\": " << jsonNum(motor.nozzle.throat) << ",\n";
    ofs << "    \"exit\": " << jsonNum(motor.nozzle.exit) << ",\n";
    ofs << "    \"efficiency\": " << jsonNum(motor.nozzle.efficiency) << ",\n";
    ofs << "    \"divAngle\": " << jsonNum(motor.nozzle.divAngle) << ",\n";
    ofs << "    \"convAngle\": " << jsonNum(motor.nozzle.convAngle) << ",\n";
    ofs << "    \"throatLength\": " << jsonNum(motor.nozzle.throatLength) << ",\n";
    ofs << "    \"convEntranceRatio\": " << jsonNum(motor.nozzle.convEntranceRatio) << ",\n";
    ofs << "    \"slagCoeff\": " << jsonNum(motor.nozzle.slagCoeff) << ",\n";
    ofs << "    \"erosionCoeff\": " << jsonNum(motor.nozzle.erosionCoeff) << ",\n";
    ofs << "    \"contourType\": " << jsonEscape(motor.nozzle.contourType == NozzleContourType::BellRao ? "BellRao" : "Conical") << ",\n";
    ofs << "    \"bellLengthPercent\": " << jsonNum(motor.nozzle.bellLengthPercent) << "\n";
    ofs << "  },\n";

    // Grains
    ofs << "  \"grains\": [\n";
    for (size_t i = 0; i < motor.grains.size(); ++i) {
        const auto& gp = motor.grains[i].params;
        ofs << "    {\n";
        ofs << "      \"type\": " << jsonEscape(grainTypeToString(gp.type)) << ",\n";
        ofs << "      \"diameter\": " << jsonNum(gp.diameter) << ",\n";
        ofs << "      \"length\": " << jsonNum(gp.length) << ",\n";
        ofs << "      \"inhibitedEnds\": " << jsonEscape(inhibitedEndsToString(gp.inhibitedEnds)) << ",\n";
        ofs << "      \"coreDiameter\": " << jsonNum(gp.coreDiameter) << ",\n";
        ofs << "      \"coreOffset\": " << jsonNum(gp.coreOffset) << ",\n";
        ofs << "      \"numFins\": " << gp.numFins << ",\n";
        ofs << "      \"finWidth\": " << jsonNum(gp.finWidth) << ",\n";
        ofs << "      \"finLength\": " << jsonNum(gp.finLength) << ",\n";
        ofs << "      \"invertedFins\": " << (gp.invertedFins ? "true" : "false") << ",\n";
        ofs << "      \"numPoints\": " << gp.numPoints << ",\n";
        ofs << "      \"pointLength\": " << jsonNum(gp.pointLength) << ",\n";
        ofs << "      \"pointWidth\": " << jsonNum(gp.pointWidth) << ",\n";
        ofs << "      \"slotWidth\": " << jsonNum(gp.slotWidth) << ",\n";
        ofs << "      \"slotLength\": " << jsonNum(gp.slotLength) << ",\n";
        ofs << "      \"slotOffset\": " << jsonNum(gp.slotOffset) << ",\n";
        ofs << "      \"rodDiameter\": " << jsonNum(gp.rodDiameter) << ",\n";
        ofs << "      \"supportDiameter\": " << jsonNum(gp.supportDiameter) << ",\n";
        ofs << "      \"forwardCoreDiameter\": " << jsonNum(gp.forwardCoreDiameter) << ",\n";
        ofs << "      \"aftCoreDiameter\": " << jsonNum(gp.aftCoreDiameter) << ",\n";
        ofs << "      \"spokeLength2\": " << jsonNum(gp.spokeLength2) << ",\n";
        ofs << "      \"spokeWidth2\": " << jsonNum(gp.spokeWidth2) << "\n";
        ofs << "    }" << (i + 1 < motor.grains.size() ? "," : "") << "\n";
    }
    ofs << "  ],\n";

    // Config
    const auto& cfg = motor.config;
    ofs << "  \"config\": {\n";
    ofs << "    \"maxPressure\": " << jsonNum(cfg.maxPressure) << ",\n";
    ofs << "    \"maxMassFlux\": " << jsonNum(cfg.maxMassFlux) << ",\n";
    ofs << "    \"maxMachNumber\": " << jsonNum(cfg.maxMachNumber) << ",\n";
    ofs << "    \"minPortThroat\": " << jsonNum(cfg.minPortThroat) << ",\n";
    ofs << "    \"flowSeparationWarnPercent\": " << jsonNum(cfg.flowSeparationWarnPercent) << ",\n";
    ofs << "    \"sepPressureRatio\": " << jsonNum(cfg.sepPressureRatio) << ",\n";
    ofs << "    \"burnoutWebThres\": " << jsonNum(cfg.burnoutWebThres) << ",\n";
    ofs << "    \"burnoutThrustThres\": " << jsonNum(cfg.burnoutThrustThres) << ",\n";
    ofs << "    \"timestep\": " << jsonNum(cfg.timestep) << ",\n";
    ofs << "    \"ambPressure\": " << jsonNum(cfg.ambPressure) << ",\n";
    ofs << "    \"grainTempK\": " << jsonNum(cfg.grainTempK) << ",\n";
    ofs << "    \"mapDim\": " << cfg.mapDim << ",\n";
    ofs << "    \"enableTransientSolver\": " << (cfg.enableTransientSolver ? "true" : "false") << ",\n";
    ofs << "    \"enableErosiveBurning\": " << (cfg.enableErosiveBurning ? "true" : "false") << ",\n";
    ofs << "    \"erosiveAlpha\": " << jsonNum(cfg.erosiveAlpha) << ",\n";
    ofs << "    \"erosiveBeta\": " << jsonNum(cfg.erosiveBeta) << ",\n";
    ofs << "    \"casingWallThicknessM\": " << jsonNum(cfg.casingWallThicknessM) << ",\n";
    ofs << "    \"casingYieldStrengthPa\": " << jsonNum(cfg.casingYieldStrengthPa) << ",\n";
    ofs << "    \"enableFlightSim\": " << (cfg.enableFlightSim ? "true" : "false") << ",\n";
    ofs << "    \"rocketDryMassKg\": " << jsonNum(cfg.rocketDryMassKg) << ",\n";
    ofs << "    \"rocketDiameterM\": " << jsonNum(cfg.rocketDiameterM) << ",\n";
    ofs << "    \"rocketCd\": " << jsonNum(cfg.rocketCd) << ",\n";
    ofs << "    \"railLengthM\": " << jsonNum(cfg.railLengthM) << "\n";
    ofs << "  }\n";
    ofs << "}\n";

    return ofs.good();
}

bool loadMotorJSON(Motor& motor, const std::string& path, std::string* errOut) {
    std::string raw;
    if (!readAllText(path, raw, errOut)) return false;

    JsonVal root;
    std::string err;
    JsonParser parser(raw);
    if (!parser.parse(root, err)) {
        if (errOut) *errOut = "JSON parse error: " + err;
        return false;
    }
    if (root.kind != JsonVal::Kind::Object) {
        if (errOut) *errOut = "JSON root must be an object";
        return false;
    }

    Motor loaded;
    loaded.name = root.getString("name", fs::path(path).stem().string());

    if (const auto* prop = root.get("propellant")) {
        loaded.propellant.name = prop->getString("name", loaded.propellant.name);
        loaded.propellant.density = prop->getDouble("density", loaded.propellant.density);
        loaded.propellant.tempSensitivitySigmaP = prop->getDouble("tempSensitivitySigmaP", loaded.propellant.tempSensitivitySigmaP);
        loaded.propellant.refTempK = prop->getDouble("refTempK", loaded.propellant.refTempK);
        if (const auto* tabs = prop->get("tabs"); tabs && tabs->kind == JsonVal::Kind::Array && !tabs->arr.empty()) {
            loaded.propellant.tabs.clear();
            for (const auto& tj : tabs->arr) {
                PropellantTab tab;
                tab.minPressure = tj.getDouble("minPressure", tab.minPressure);
                tab.maxPressure = tj.getDouble("maxPressure", tab.maxPressure);
                tab.a = tj.getDouble("a", tab.a);
                tab.n = tj.getDouble("n", tab.n);
                tab.k = tj.getDouble("k", tab.k);
                tab.t = tj.getDouble("t", tab.t);
                tab.m = tj.getDouble("m", tab.m);
                loaded.propellant.tabs.push_back(tab);
            }
        }
    }

    if (const auto* noz = root.get("nozzle")) {
        loaded.nozzle.throat = noz->getDouble("throat", loaded.nozzle.throat);
        loaded.nozzle.exit = noz->getDouble("exit", loaded.nozzle.exit);
        loaded.nozzle.efficiency = noz->getDouble("efficiency", loaded.nozzle.efficiency);
        loaded.nozzle.divAngle = noz->getDouble("divAngle", loaded.nozzle.divAngle);
        loaded.nozzle.convAngle = noz->getDouble("convAngle", loaded.nozzle.convAngle);
        loaded.nozzle.throatLength = noz->getDouble("throatLength", loaded.nozzle.throatLength);
        loaded.nozzle.convEntranceRatio = noz->getDouble("convEntranceRatio", loaded.nozzle.convEntranceRatio);
        loaded.nozzle.slagCoeff = noz->getDouble("slagCoeff", loaded.nozzle.slagCoeff);
        loaded.nozzle.erosionCoeff = noz->getDouble("erosionCoeff", loaded.nozzle.erosionCoeff);
        std::string ct = toLowerStr(noz->getString("contourType", "Conical"));
        loaded.nozzle.contourType = (ct == "bellrao" || ct == "bell" || ct == "rao")
                                        ? NozzleContourType::BellRao
                                        : NozzleContourType::Conical;
        loaded.nozzle.bellLengthPercent = noz->getDouble("bellLengthPercent", loaded.nozzle.bellLengthPercent);
    }

    if (const auto* grains = root.get("grains"); grains && grains->kind == JsonVal::Kind::Array) {
        loaded.grains.clear();
        for (const auto& gj : grains->arr) {
            GrainParams gp;
            gp.type = parseGrainTypeFlexible(gj.getString("type", "BATES"));
            gp.diameter = gj.getDouble("diameter", gp.diameter);
            gp.length = gj.getDouble("length", gp.length);
            gp.inhibitedEnds = inhibitedEndsFromString(gj.getString("inhibitedEnds", "Neither"));
            gp.coreDiameter = gj.getDouble("coreDiameter", gp.coreDiameter);
            gp.coreOffset = gj.getDouble("coreOffset", gp.coreOffset);
            gp.numFins = gj.getInt("numFins", gp.numFins);
            gp.finWidth = gj.getDouble("finWidth", gp.finWidth);
            gp.finLength = gj.getDouble("finLength", gp.finLength);
            gp.invertedFins = gj.getBool("invertedFins", gp.invertedFins);
            gp.numPoints = gj.getInt("numPoints", gp.numPoints);
            gp.pointLength = gj.getDouble("pointLength", gp.pointLength);
            gp.pointWidth = gj.getDouble("pointWidth", gp.pointWidth);
            gp.slotWidth = gj.getDouble("slotWidth", gp.slotWidth);
            gp.slotLength = gj.getDouble("slotLength", gp.slotLength);
            gp.slotOffset = gj.getDouble("slotOffset", gp.slotOffset);
            gp.rodDiameter = gj.getDouble("rodDiameter", gp.rodDiameter);
            gp.supportDiameter = gj.getDouble("supportDiameter", gp.supportDiameter);
            gp.forwardCoreDiameter = gj.getDouble("forwardCoreDiameter", gp.forwardCoreDiameter);
            gp.aftCoreDiameter = gj.getDouble("aftCoreDiameter", gp.aftCoreDiameter);
            gp.spokeLength2 = gj.getDouble("spokeLength2", gp.spokeLength2);
            gp.spokeWidth2 = gj.getDouble("spokeWidth2", gp.spokeWidth2);
            loaded.grains.emplace_back(gp);
        }
    }

    if (const auto* cfg = root.get("config")) {
        auto& c = loaded.config;
        c.maxPressure = cfg->getDouble("maxPressure", c.maxPressure);
        c.maxMassFlux = cfg->getDouble("maxMassFlux", c.maxMassFlux);
        c.maxMachNumber = cfg->getDouble("maxMachNumber", c.maxMachNumber);
        c.minPortThroat = cfg->getDouble("minPortThroat", c.minPortThroat);
        c.flowSeparationWarnPercent = cfg->getDouble("flowSeparationWarnPercent", c.flowSeparationWarnPercent);
        c.sepPressureRatio = cfg->getDouble("sepPressureRatio", c.sepPressureRatio);
        c.burnoutWebThres = cfg->getDouble("burnoutWebThres", c.burnoutWebThres);
        c.burnoutThrustThres = cfg->getDouble("burnoutThrustThres", c.burnoutThrustThres);
        c.timestep = cfg->getDouble("timestep", c.timestep);
        c.ambPressure = cfg->getDouble("ambPressure", c.ambPressure);
        c.grainTempK = cfg->getDouble("grainTempK", c.grainTempK);
        c.mapDim = cfg->getInt("mapDim", c.mapDim);
        c.enableTransientSolver = cfg->getBool("enableTransientSolver", c.enableTransientSolver);
        c.enableErosiveBurning = cfg->getBool("enableErosiveBurning", c.enableErosiveBurning);
        c.erosiveAlpha = cfg->getDouble("erosiveAlpha", c.erosiveAlpha);
        c.erosiveBeta = cfg->getDouble("erosiveBeta", c.erosiveBeta);
        c.casingWallThicknessM = cfg->getDouble("casingWallThicknessM", c.casingWallThicknessM);
        c.casingYieldStrengthPa = cfg->getDouble("casingYieldStrengthPa", c.casingYieldStrengthPa);
        c.enableFlightSim = cfg->getBool("enableFlightSim", c.enableFlightSim);
        c.rocketDryMassKg = cfg->getDouble("rocketDryMassKg", c.rocketDryMassKg);
        c.rocketDiameterM = cfg->getDouble("rocketDiameterM", c.rocketDiameterM);
        c.rocketCd = cfg->getDouble("rocketCd", c.rocketCd);
        c.railLengthM = cfg->getDouble("railLengthM", c.railLengthM);
    }

    motor = std::move(loaded);
    return true;
}

// ============================================================================
// OpenMotor .ric YAML-Subset Writer & Parser
// ============================================================================
bool saveOpenMotorRIC(const Motor& motor, const std::string& path) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) return false;

    ofs << "version: 0.6.0\n";
    ofs << "type: Motor\n";
    ofs << "data:\n";
    ofs << "  name: " << motor.name << "\n";

    // Nozzle
    ofs << "  nozzle:\n";
    ofs << "    throat: " << jsonNum(motor.nozzle.throat) << "\n";
    ofs << "    exit: " << jsonNum(motor.nozzle.exit) << "\n";
    ofs << "    efficiency: " << jsonNum(motor.nozzle.efficiency) << "\n";
    ofs << "    divAngle: " << jsonNum(motor.nozzle.divAngle) << "\n";
    ofs << "    convAngle: " << jsonNum(motor.nozzle.convAngle) << "\n";
    ofs << "    throatLength: " << jsonNum(motor.nozzle.throatLength) << "\n";
    ofs << "    slagCoeff: " << jsonNum(motor.nozzle.slagCoeff) << "\n";
    ofs << "    erosionCoeff: " << jsonNum(motor.nozzle.erosionCoeff) << "\n";

    // Propellant
    ofs << "  propellant:\n";
    ofs << "    name: " << motor.propellant.name << "\n";
    ofs << "    density: " << jsonNum(motor.propellant.density) << "\n";
    ofs << "    tabs:\n";
    for (const auto& t : motor.propellant.tabs) {
        ofs << "    - minPressure: " << jsonNum(t.minPressure) << "\n";
        ofs << "      maxPressure: " << jsonNum(t.maxPressure) << "\n";
        ofs << "      a: " << jsonNum(t.a) << "\n";
        ofs << "      n: " << jsonNum(t.n) << "\n";
        ofs << "      k: " << jsonNum(t.k) << "\n";
        ofs << "      t: " << jsonNum(t.t) << "\n";
        ofs << "      m: " << jsonNum(t.m) << "\n";
    }

    // Grains
    ofs << "  grains:\n";
    for (const auto& g : motor.grains) {
        const auto& p = g.params;
        ofs << "  - type: " << grainTypeToOpenMotorRIC(p.type) << "\n";
        ofs << "    properties:\n";
        ofs << "      diameter: " << jsonNum(p.diameter) << "\n";
        ofs << "      length: " << jsonNum(p.length) << "\n";
        ofs << "      inhibitedEnds: " << inhibitedEndsToString(p.inhibitedEnds) << "\n";
        switch (p.type) {
            case GrainType::BATES:
                ofs << "      coreDiameter: " << jsonNum(p.coreDiameter) << "\n";
                break;
            case GrainType::Finocyl:
                ofs << "      coreDiameter: " << jsonNum(p.coreDiameter) << "\n";
                ofs << "      numFins: " << p.numFins << "\n";
                ofs << "      finWidth: " << jsonNum(p.finWidth) << "\n";
                ofs << "      finLength: " << jsonNum(p.finLength) << "\n";
                ofs << "      invertedFins: " << (p.invertedFins ? "true" : "false") << "\n";
                break;
            case GrainType::Star:
                ofs << "      numPoints: " << p.numPoints << "\n";
                ofs << "      pointLength: " << jsonNum(p.pointLength) << "\n";
                ofs << "      pointWidth: " << jsonNum(p.pointWidth) << "\n";
                break;
            case GrainType::MoonBurner:
                ofs << "      coreDiameter: " << jsonNum(p.coreDiameter) << "\n";
                ofs << "      coreOffset: " << jsonNum(p.coreOffset) << "\n";
                break;
            case GrainType::CGrain:
            case GrainType::DGrain:
            case GrainType::XCore:
                ofs << "      slotWidth: " << jsonNum(p.slotWidth) << "\n";
                ofs << "      slotLength: " << jsonNum(p.slotLength) << "\n";
                ofs << "      slotOffset: " << jsonNum(p.slotOffset) << "\n";
                break;
            case GrainType::RodTube:
                ofs << "      coreDiameter: " << jsonNum(p.coreDiameter) << "\n";
                ofs << "      rodDiameter: " << jsonNum(p.rodDiameter) << "\n";
                ofs << "      supportDiameter: " << jsonNum(p.supportDiameter) << "\n";
                break;
            case GrainType::Conical:
                ofs << "      forwardCoreDiameter: " << jsonNum(p.forwardCoreDiameter) << "\n";
                ofs << "      aftCoreDiameter: " << jsonNum(p.aftCoreDiameter) << "\n";
                break;
            case GrainType::EndBurner:
                break;
            case GrainType::WagonWheel:
                ofs << "      coreDiameter: " << jsonNum(p.coreDiameter) << "\n";
                ofs << "      numFins: " << p.numFins << "\n";
                ofs << "      finWidth: " << jsonNum(p.finWidth) << "\n";
                ofs << "      finLength: " << jsonNum(p.finLength) << "\n";
                ofs << "      spokeLength2: " << jsonNum(p.spokeLength2) << "\n";
                ofs << "      spokeWidth2: " << jsonNum(p.spokeWidth2) << "\n";
                break;
        }
    }

    // Config
    const auto& cfg = motor.config;
    ofs << "  config:\n";
    ofs << "    maxPressure: " << jsonNum(cfg.maxPressure) << "\n";
    ofs << "    maxMassFlux: " << jsonNum(cfg.maxMassFlux) << "\n";
    ofs << "    maxMachNumber: " << jsonNum(cfg.maxMachNumber) << "\n";
    ofs << "    minPortThroat: " << jsonNum(cfg.minPortThroat) << "\n";
    ofs << "    flowSeparationWarnPercent: " << jsonNum(cfg.flowSeparationWarnPercent) << "\n";
    ofs << "    burnoutWebThres: " << jsonNum(cfg.burnoutWebThres) << "\n";
    ofs << "    burnoutThrustThres: " << jsonNum(cfg.burnoutThrustThres) << "\n";
    ofs << "    timestep: " << jsonNum(cfg.timestep) << "\n";
    ofs << "    ambPressure: " << jsonNum(cfg.ambPressure) << "\n";
    ofs << "    mapDim: " << cfg.mapDim << "\n";

    return ofs.good();
}

bool loadOpenMotorRIC(Motor& motor, const std::string& path, std::string* errOut) {
    std::string raw;
    if (!readAllText(path, raw, errOut)) return false;

    YamlNode root;
    if (!parseYamlDocument(raw, root)) {
        if (errOut) *errOut = "Failed to parse .ric YAML file: " + path;
        return false;
    }

    const YamlNode* dataNode = root.get("data");
    if (!dataNode) dataNode = &root;

    Motor loaded;
    loaded.name = dataNode->getStr("name", root.getStr("name", fs::path(path).stem().string()));

    if (const auto* noz = dataNode->get("nozzle")) {
        loaded.nozzle.throat = noz->getDbl("throat", loaded.nozzle.throat);
        loaded.nozzle.exit = noz->getDbl("exit", loaded.nozzle.exit);
        loaded.nozzle.efficiency = noz->getDbl("efficiency", loaded.nozzle.efficiency);
        loaded.nozzle.divAngle = noz->getDbl("divAngle", loaded.nozzle.divAngle);
        loaded.nozzle.convAngle = noz->getDbl("convAngle", loaded.nozzle.convAngle);
        loaded.nozzle.throatLength = noz->getDbl("throatLength", loaded.nozzle.throatLength);
        loaded.nozzle.slagCoeff = noz->getDbl("slagCoeff", loaded.nozzle.slagCoeff);
        loaded.nozzle.erosionCoeff = noz->getDbl("erosionCoeff", loaded.nozzle.erosionCoeff);
        std::string ct = toLowerStr(noz->getStr("contourType", "Conical"));
        if (ct == "bellrao" || ct == "bell" || ct == "rao") loaded.nozzle.contourType = NozzleContourType::BellRao;
        loaded.nozzle.bellLengthPercent = noz->getDbl("bellLengthPercent", loaded.nozzle.bellLengthPercent);
    }

    if (const auto* prop = dataNode->get("propellant")) {
        loaded.propellant.name = prop->getStr("name", loaded.propellant.name);
        loaded.propellant.density = prop->getDbl("density", loaded.propellant.density);
        if (const auto* tabs = prop->get("tabs"); tabs && tabs->kind == YamlNode::Kind::List && !tabs->listItems.empty()) {
            loaded.propellant.tabs.clear();
            for (const auto& tn : tabs->listItems) {
                PropellantTab tab;
                tab.minPressure = tn.getDbl("minPressure", tab.minPressure);
                tab.maxPressure = tn.getDbl("maxPressure", tab.maxPressure);
                tab.a = tn.getDbl("a", tab.a);
                tab.n = tn.getDbl("n", tab.n);
                tab.k = tn.getDbl("k", tab.k);
                tab.t = tn.getDbl("t", tab.t);
                tab.m = tn.getDbl("m", tab.m);
                loaded.propellant.tabs.push_back(tab);
            }
        }
    }

    if (const auto* grains = dataNode->get("grains"); grains && grains->kind == YamlNode::Kind::List) {
        loaded.grains.clear();
        for (const auto& gn : grains->listItems) {
            GrainParams gp;
            gp.type = parseGrainTypeFlexible(gn.getStr("type", "BATES"));
            const YamlNode* props = gn.get("properties");
            if (!props) props = &gn;

            gp.diameter = props->getDbl("diameter", gp.diameter);
            gp.length = props->getDbl("length", gp.length);
            gp.inhibitedEnds = inhibitedEndsFromString(props->getStr("inhibitedEnds", "Neither"));
            gp.coreDiameter = props->getDbl("coreDiameter", gp.coreDiameter);
            gp.coreOffset = props->getDbl("coreOffset", gp.coreOffset);
            gp.numFins = props->getInt("numFins", gp.numFins);
            gp.finWidth = props->getDbl("finWidth", gp.finWidth);
            gp.finLength = props->getDbl("finLength", gp.finLength);
            gp.invertedFins = props->getBool("invertedFins", gp.invertedFins);
            gp.numPoints = props->getInt("numPoints", gp.numPoints);
            gp.pointLength = props->getDbl("pointLength", gp.pointLength);
            gp.pointWidth = props->getDbl("pointWidth", gp.pointWidth);
            gp.slotWidth = props->getDbl("slotWidth", gp.slotWidth);
            gp.slotLength = props->getDbl("slotLength", gp.slotLength);
            gp.slotOffset = props->getDbl("slotOffset", gp.slotOffset);
            gp.rodDiameter = props->getDbl("rodDiameter", gp.rodDiameter);
            gp.supportDiameter = props->getDbl("supportDiameter", gp.supportDiameter);
            gp.forwardCoreDiameter = props->getDbl("forwardCoreDiameter", gp.forwardCoreDiameter);
            gp.aftCoreDiameter = props->getDbl("aftCoreDiameter", gp.aftCoreDiameter);
            gp.spokeLength2 = props->getDbl("spokeLength2", gp.spokeLength2);
            gp.spokeWidth2 = props->getDbl("spokeWidth2", gp.spokeWidth2);
            loaded.grains.emplace_back(gp);
        }
    }

    if (const auto* cfg = dataNode->get("config")) {
        auto& c = loaded.config;
        c.maxPressure = cfg->getDbl("maxPressure", c.maxPressure);
        c.maxMassFlux = cfg->getDbl("maxMassFlux", c.maxMassFlux);
        c.maxMachNumber = cfg->getDbl("maxMachNumber", c.maxMachNumber);
        c.minPortThroat = cfg->getDbl("minPortThroat", c.minPortThroat);
        c.flowSeparationWarnPercent = cfg->getDbl("flowSeparationWarnPercent", c.flowSeparationWarnPercent);
        c.burnoutWebThres = cfg->getDbl("burnoutWebThres", c.burnoutWebThres);
        c.burnoutThrustThres = cfg->getDbl("burnoutThrustThres", c.burnoutThrustThres);
        c.timestep = cfg->getDbl("timestep", c.timestep);
        c.ambPressure = cfg->getDbl("ambPressure", c.ambPressure);
        c.mapDim = cfg->getInt("mapDim", c.mapDim);
    }

    if (loaded.grains.empty() && loaded.propellant.tabs.empty()) {
        if (errOut) *errOut = "Parsed .ric file had no grains or propellant tabs";
        return false;
    }

    motor = std::move(loaded);
    return true;
}

bool loadMotorFile(Motor& motor, const std::string& path, std::string* errOut) {
    std::string ext = toLowerStr(fs::path(path).extension().string());
    if (ext == ".ric" || ext == ".yaml" || ext == ".yml") {
        return loadOpenMotorRIC(motor, path, errOut);
    }
    if (ext == ".json") {
        return loadMotorJSON(motor, path, errOut);
    }
    // Sniff content
    std::string raw;
    if (!readAllText(path, raw, errOut)) return false;
    std::string trimmed = trimStr(raw);
    if (!trimmed.empty() && trimmed.front() == '{') {
        return loadMotorJSON(motor, path, errOut);
    }
    return loadOpenMotorRIC(motor, path, errOut);
}

// ============================================================================
// RASP .eng Thrust Curve Export (OpenRocket / RockSim compatible)
// ============================================================================
bool exportRaspENG(const Motor& motor, const SimResult& sim, const std::string& path,
                   const std::string& manufacturer) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) return false;

    auto sanitizeToken = [](const std::string& s, const std::string& fallback) {
        std::string out;
        for (char c : s) {
            if (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_') out.push_back(c);
            else if (c == ' ') out.push_back('_');
        }
        return out.empty() ? fallback : out;
    };

    double maxGrainDia = 0.0;
    double propLen = 0.0;
    for (const auto& g : motor.grains) {
        maxGrainDia = std::max(maxGrainDia, g.params.diameter);
        propLen += g.params.length;
    }
    if (maxGrainDia <= 0.0) maxGrainDia = 0.098;
    double diaMm = (maxGrainDia + 2.0 * motor.config.casingWallThicknessM) * 1000.0;
    double lenMm = (sim.totalMotorLength > 0.0 ? sim.totalMotorLength
                                               : (propLen + motor.nozzle.getTotalLength(maxGrainDia) + 0.025)) * 1000.0;
    double propMassKg = std::max(0.001, sim.propellantMass);
    double totalMassKg = propMassKg * 1.35 + 0.15; // reasonable hardware estimate

    std::string motorCode = sanitizeToken(motor.name, "HyperMotor");
    std::string mfgCode = sanitizeToken(manufacturer, "HyperMotor");

    ofs << "; RASP thrust curve generated by HyperMotor\n";
    ofs << "; Motor: " << motor.name << " (" << sim.impulseClass << ")  Propellant: " << motor.propellant.name << "\n";
    ofs << motorCode << " "
        << std::fixed << std::setprecision(1) << diaMm << " "
        << std::fixed << std::setprecision(1) << lenMm << " "
        << "P "
        << std::fixed << std::setprecision(4) << propMassKg << " "
        << std::fixed << std::setprecision(4) << totalMassKg << " "
        << mfgCode << "\n";

    size_t n = std::min(sim.time.size(), sim.force.size());
    if (n == 0) {
        ofs << "  0.010 0.0\n";
        return ofs.good();
    }

    // RASP requires strictly increasing t > 0 and ending at thrust = 0.0
    size_t stride = (n > 180) ? (n / 150) : 1;
    double lastT = 0.0;
    for (size_t i = 0; i < n; i += stride) {
        double t = sim.time[i];
        double f = std::max(0.0, sim.force[i]);
        if (t <= 0.0) t = 0.001;
        if (t <= lastT) continue;
        ofs << "  " << std::fixed << std::setprecision(4) << t
            << " " << std::fixed << std::setprecision(2) << f << "\n";
        lastT = t;
    }

    double endT = std::max(lastT + 0.005, sim.time.back());
    if (sim.force.back() > 1e-3 || endT > lastT) {
        ofs << "  " << std::fixed << std::setprecision(4) << (endT + (sim.force.back() > 1e-3 ? 0.010 : 0.0))
            << " 0.00\n";
    }
    return ofs.good();
}

// ============================================================================
// Full Time-Series CSV Export
// ============================================================================
bool exportSimCSV(const Motor& motor, const SimResult& sim, const std::string& path) {
    (void)motor;
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) return false;

    ofs << "time_s,kn,pressure_Pa,pressure_MPa,exitPressure_Pa,force_N,"
        << "totalMassPropellant_kg,totalMassFlow_kg_s,peakMassFlux_kg_m2s,peakMach,volumeLoading_pct,dThroat_m\n";

    size_t n = sim.time.size();
    auto at = [](const std::vector<double>& v, size_t i) -> double {
        return (i < v.size()) ? v[i] : 0.0;
    };

    for (size_t i = 0; i < n; ++i) {
        double pPa = at(sim.pressure, i);
        ofs << std::setprecision(6) << sim.time[i] << ","
            << std::setprecision(6) << at(sim.kn, i) << ","
            << std::setprecision(3) << pPa << ","
            << std::setprecision(6) << (pPa / 1e6) << ","
            << std::setprecision(3) << at(sim.exitPressure, i) << ","
            << std::setprecision(4) << at(sim.force, i) << ","
            << std::setprecision(6) << at(sim.totalMassPropellant, i) << ","
            << std::setprecision(6) << at(sim.totalMassFlow, i) << ","
            << std::setprecision(4) << at(sim.peakMassFlux, i) << ","
            << std::setprecision(5) << at(sim.peakMach, i) << ","
            << std::setprecision(4) << at(sim.volumeLoading, i) << ","
            << std::setprecision(6) << at(sim.dThroat, i) << "\n";
    }
    return ofs.good();
}

// ============================================================================
// Complete Engineering Design Package Export
// ============================================================================
bool exportDesignPackageAll(const Motor& motor, const SimResult& sim,
                            const std::string& outputDir,
                            const OptimizationReport* optReport,
                            UnitSystem units) {
    std::error_code ec;
    fs::path dir(outputDir);
    if (!fs::exists(dir, ec)) {
        if (!fs::create_directories(dir, ec)) {
            return false;
        }
    }

    auto join = [&](const std::string& file) {
        return (dir / file).string();
    };

    bool ok = true;
    if (!saveMotorJSON(motor, join("motor.json"))) ok = false;
    if (!saveOpenMotorRIC(motor, join("motor.ric"))) ok = false;
    if (!exportRaspENG(motor, sim, join("motor.eng"))) ok = false;
    if (!exportSimCSV(motor, sim, join("simulation.csv"))) ok = false;

    if (!exportMotorAssemblyBlueprintSVG(motor, sim, join("blueprint_motor.svg"), units)) ok = false;
    if (!exportNozzleBlueprintSVG(motor, sim, join("blueprint_nozzle.svg"), units)) ok = false;
    if (!exportGrainCrossSectionsSVG(motor, join("blueprint_grains.svg"), 256, 12, units)) ok = false;

    Grain refGrain = motor.grains.empty() ? Grain{} : motor.grains.front();
    if (!exportGrainRegressionPNG(refGrain, join("grain_regression.png"), 720)) ok = false;
    if (!exportNozzleMachFieldPNG(motor, sim, join("nozzle_mach.png"))) ok = false;
    if (!exportMotorCutawayPNG(motor, sim, join("motor_cutaway.png"))) ok = false;
    if (!exportPerformanceDashboardPNG(motor, sim, join("dashboard.png"), units)) ok = false;
    if (!exportEngineeringReportHTML(motor, sim, join("report.html"), optReport, units)) ok = false;

    return ok;
}

} // namespace hypermotor

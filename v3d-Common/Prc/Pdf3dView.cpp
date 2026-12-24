#include "Pdf3dView.h"

#include "PrcBitStream.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <list>
#include <map>
#include <optional>
#include <set>
#include <string_view>

namespace {

struct Value {
    enum Type { Null, Boolean, Number, String, Name, Array, Dictionary, Reference };

    Type type{ Null };
    double number{ 0.0 };               // Number, Boolean, and object number of a Reference
    std::string string;                 // String, Name
    std::vector<Value> array;
    std::map<std::string, Value> dictionary;

    const Value* find(const std::string& key) const {
        const auto entry = dictionary.find(key);
        return entry == dictionary.end() ? nullptr : &entry->second;
    }
    bool isName(const char* name) const { return type == Name && string == name; }
};

bool isSpace(char c) { return c == ' ' || c == '\n' || c == '\r' || c == '\t' || c == '\f' || c == '\0'; }
bool isDelimiter(char c) { return std::strchr("()<>[]{}/%", c) != nullptr && c != '\0'; }
bool isDigit(char c) { return c >= '0' && c <= '9'; }

int hexDigit(char c) {
    if (isDigit(c))
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

class Parser {
public:
    Parser(std::string_view text, std::size_t position = 0)
        : m_Text(text), position(position) { }

    // Returns nothing if there is no valid value.
    std::optional<Value> value(int depth = 0) {
        skipSpace();
        if (depth > 50 || position >= m_Text.size())
            return { };
        const char c = m_Text[position];
        if (c == '/')
            return name();
        if (c == '(')
            return literalString();
        if (c == '[')
            return array(depth);
        if (c == '<')
            return position + 1 < m_Text.size() && m_Text[position + 1] == '<' ? dictionary(depth) : hexString();
        if (isDigit(c) || c == '-' || c == '+' || c == '.')
            return numberOrReference();
        return keyword();
    }

    void skipSpace() {
        while (position < m_Text.size()) {
            if (isSpace(m_Text[position])) {
                ++position;
            } else if (m_Text[position] == '%') {
                while (position < m_Text.size() && m_Text[position] != '\n' && m_Text[position] != '\r')
                    ++position;
            } else {
                return;
            }
        }
    }

    bool accept(std::string_view word) {
        if (m_Text.substr(position, word.size()) != word)
            return false;
        position += word.size();
        return true;
    }

private:
    std::string_view m_Text;

public:
    std::size_t position;

private:
    std::string_view token() {
        const std::size_t start = position;
        while (position < m_Text.size() && !isSpace(m_Text[position]) && !isDelimiter(m_Text[position]))
            ++position;
        return m_Text.substr(start, position - start);
    }

    static Value make(Value::Type type) {
        Value v;
        v.type = type;
        return v;
    }

    std::optional<Value> name() {
        ++position;
        Value v = make(Value::Name);
        const std::string_view t = token();
        for (std::size_t i = 0; i < t.size(); ++i) {
            if (t[i] == '#' && i + 2 < t.size() && hexDigit(t[i + 1]) >= 0 && hexDigit(t[i + 2]) >= 0) {
                v.string += static_cast<char>(16 * hexDigit(t[i + 1]) + hexDigit(t[i + 2]));
                i += 2;
            } else {
                v.string += t[i];
            }
        }
        return v;
    }

    std::optional<Value> literalString() {
        Value v = make(Value::String);
        int open = 1;
        for (++position; position < m_Text.size(); ++position) {
            char c = m_Text[position];
            if (c == '(') {
                ++open;
            } else if (c == ')') {
                if (--open == 0) {
                    ++position;
                    return v;
                }
            } else if (c == '\\') {
                if (++position >= m_Text.size())
                    return { };
                c = m_Text[position];
                if (c >= '0' && c <= '7') {
                    int code = 0;
                    std::size_t end = position + 3;
                    for (; position < end && position < m_Text.size() && m_Text[position] >= '0' && m_Text[position] <= '7'; ++position)
                        code = 8 * code + m_Text[position] - '0';
                    --position;
                    c = static_cast<char>(code);
                } else if (c == '\n' || c == '\r') {
                    if (c == '\r' && position + 1 < m_Text.size() && m_Text[position + 1] == '\n')
                        ++position;
                    continue;
                } else if (const std::size_t escape = std::string_view("nrtbf").find(c); escape != std::string_view::npos) {
                    c = "\n\r\t\b\f"[escape];
                }
            }
            v.string += c;
        }
        return { };
    }

    std::optional<Value> hexString() {
        Value v = make(Value::String);
        int high = -1;
        for (++position; position < m_Text.size(); ++position) {
            const char c = m_Text[position];
            if (c == '>') {
                ++position;
                if (high >= 0)
                    v.string += static_cast<char>(16 * high);
                return v;
            }
            const int digit = hexDigit(c);
            if (digit < 0)
                continue;
            if (high < 0) {
                high = digit;
            } else {
                v.string += static_cast<char>(16 * high + digit);
                high = -1;
            }
        }
        return { };
    }

    std::optional<Value> array(int depth) {
        Value v = make(Value::Array);
        ++position;
        while (true) {
            skipSpace();
            if (accept("]"))
                return v;
            auto element = value(depth + 1);
            if (!element)
                return { };
            v.array.push_back(std::move(*element));
        }
    }

    std::optional<Value> dictionary(int depth) {
        Value v = make(Value::Dictionary);
        position += 2;
        while (true) {
            skipSpace();
            if (accept(">>"))
                return v;
            if (position >= m_Text.size() || m_Text[position] != '/')
                return { };
            const auto key = name();
            auto entry = value(depth + 1);
            if (!key || !entry)
                return { };
            v.dictionary[key->string] = std::move(*entry);
        }
    }

    std::optional<Value> numberOrReference() {
        const std::string_view text = token();
        Value v = make(Value::Number);
        const char* start = text.data() + (text.front() == '+');
        const auto [end, error] = std::from_chars(start, text.data() + text.size(), v.number);
        if (error != std::errc() || end != text.data() + text.size() || !std::isfinite(v.number))
            return { };

        // "12 0 R"
        if (isDigit(text.front()) && text.find('.') == std::string_view::npos) {
            const std::size_t before = position;
            skipSpace();
            const std::string_view generation = token();
            if (!generation.empty() && generation.find_first_not_of("0123456789") == std::string_view::npos) {
                skipSpace();
                if (token() == "R") {
                    v.type = Value::Reference;
                    return v;
                }
            }
            position = before;
        }
        return v;
    }

    std::optional<Value> keyword() {
        const std::string_view text = token();
        if (text == "null")
            return Value{ };
        if (text == "true" || text == "false") {
            Value v = make(Value::Boolean);
            v.number = text == "true";
            return v;
        }
        return { };
    }
};

class Objects {
public:
    Objects(std::string_view file) {
        // Later objects replace earlier ones, as in files with updates
        for (std::size_t found = 0; (found = file.find(" obj", found)) != std::string_view::npos;) {
            const auto number = objectNumber(file, found);
            const std::size_t start = found += 4;
            if (!number)
                continue;
            Parser parser(file, start);
            const auto object = parser.value();
            if (!object)
                continue;
            found = parser.position;
            parser.skipSpace();
            if (object->type == Value::Dictionary && parser.accept("stream")) {
                std::size_t data = parser.position;
                if (data < file.size() && file[data] == '\r')
                    ++data;
                if (data < file.size() && file[data] == '\n')
                    ++data;
                const std::size_t end = std::min(file.find("endstream", data), file.size());
                objectStream(*object, file.substr(data, end - data));
                found = end;
            } else {
                add(*number, file.substr(start), *object);
            }
        }
    }

    // Follows references. Never returns a Reference.
    const Value* resolve(const Value* value) {
        for (int i = 0; value && value->type == Value::Reference; ++i) {
            const long number = static_cast<long>(value->number);
            const auto text = m_Texts.find(number);
            if (i == 20 || text == m_Texts.end())
                return nullptr;
            auto object = m_Objects.find(number);
            if (object == m_Objects.end())
                object = m_Objects.emplace(number, Parser(text->second).value().value_or(Value{ })).first;
            value = &object->second;
        }
        return value;
    }

    const Value* find(const Value* dictionary, const char* key) {
        dictionary = resolve(dictionary);
        return dictionary ? resolve(dictionary->find(key)) : nullptr;
    }

    std::vector<const Value*> annotations() {
        std::vector<const Value*> result;
        for (const long number : m_Annotations) {
            Value reference;
            reference.type = Value::Reference;
            reference.number = static_cast<double>(number);
            if (const Value* annotation = resolve(&reference))
                result.push_back(annotation);
        }
        return result;
    }

private:
    std::map<long, std::string_view> m_Texts;   // Where the objects start
    std::map<long, Value> m_Objects;            // The objects that were needed
    std::set<long> m_Annotations;
    std::list<std::string> m_Streams;           // Decompressed
    std::size_t m_Decompressed{ 0 };

    void add(long number, std::string_view text, const Value& object) {
        m_Texts[number] = text;
        const Value* subtype = object.find("Subtype");
        if (subtype && subtype->isName("RichMedia"))
            m_Annotations.insert(number);
        else
            m_Annotations.erase(number);
    }

    // The number in "12 0 obj", before the space at position
    static std::optional<long> objectNumber(std::string_view file, std::size_t position) {
        const auto digitsBefore = [&](std::size_t end) {
            std::size_t start = end;
            while (start > 0 && end - start < 10 && isDigit(file[start - 1]))
                --start;
            return start;
        };
        const std::size_t generation = digitsBefore(position);
        if (generation == position || generation == 0 || !isSpace(file[generation - 1]))
            return { };
        std::size_t end = generation - 1;
        while (end > 0 && isSpace(file[end - 1]))
            --end;
        const std::size_t start = digitsBefore(end);
        long number = 0;
        if (std::from_chars(file.data() + start, file.data() + end, number).ec != std::errc() || start == end)
            return { };
        return number;
    }

    // Objects without streams can be stored together in a compressed stream
    void objectStream(const Value& dictionary, std::string_view data) {
        const Value* type = dictionary.find("Type");
        const Value* filter = dictionary.find("Filter");
        const Value* count = dictionary.find("N");
        const Value* first = dictionary.find("First");
        if (!type || !type->isName("ObjStm") || !count || !first || dictionary.find("DecodeParms"))
            return;
        if (filter && filter->type == Value::Array && filter->array.size() == 1)
            filter = &filter->array[0];

        std::string& text = m_Streams.emplace_back();
        if (!filter) {
            text = data;
        } else if (filter->isName("FlateDecode")) {
            try {
                const auto bytes = prcInflate(reinterpret_cast<const uint8_t*>(data.data()), data.size());
                text.assign(bytes.begin(), bytes.end());
            } catch (const PrcError&) {
                return;     // Corrupt or encrypted
            }
        }
        m_Decompressed += text.size();
        if (m_Decompressed > std::size_t(256) << 20)
            return;

        const std::string_view view = text;
        Parser header(view);
        for (double i = 0; i < count->number; ++i) {
            const auto number = header.value();
            const auto offset = header.value();
            if (!number || !offset || number->type != Value::Number || offset->type != Value::Number)
                return;
            const double position = first->number + offset->number;
            if (!(position >= 0 && position < text.size()) || !(number->number >= 0 && number->number < 1e10))
                continue;
            const std::string_view start = view.substr(static_cast<std::size_t>(position));
            if (const auto object = Parser(start).value())
                add(static_cast<long>(number->number), start, *object);
        }
    }
};

std::optional<double> number(const Value* value) {
    if (!value || value->type != Value::Number)
        return { };
    return value->number;
}

// Reads a 3D view dictionary (ISO 32000-2, 13.6.4)
std::optional<Pdf3dView> readView(Objects& objects, const Value* dictionary) {
    Pdf3dView view;
    const Value* matrix = objects.find(dictionary, "C2W");
    if (!matrix || matrix->array.size() != 12)
        return { };
    for (std::size_t i = 0; i < 12; ++i) {
        const auto element = number(objects.resolve(&matrix->array[i]));
        if (!element)
            return { };
        view.cameraToWorld[i] = *element;
    }
    view.distance = number(objects.find(dictionary, "CO")).value_or(0.0);

    const Value* projection = objects.find(dictionary, "P");
    const Value* type = objects.find(projection, "Subtype");
    view.orthographic = type && type->isName("O");
    view.angleOfView = number(objects.find(projection, "FOV")).value_or(view.angleOfView);
    view.scale = number(objects.find(projection, "OS")).value_or(view.scale);
    view.fit = view.orthographic ? Pdf3dView::Fit::Absolute : Pdf3dView::Fit::Width;
    if (const Value* fit = objects.find(projection, view.orthographic ? "OB" : "PS")) {
        if (fit->isName("W"))
            view.fit = Pdf3dView::Fit::Width;
        else if (fit->isName("H"))
            view.fit = Pdf3dView::Fit::Height;
        else if (fit->isName("Min"))
            view.fit = Pdf3dView::Fit::Min;
        else if (fit->isName("Max"))
            view.fit = Pdf3dView::Fit::Max;
    }

    const Value* color = objects.find(objects.find(dictionary, "BG"), "C");
    if (color && color->array.size() == 3)
        for (std::size_t i = 0; i < 3; ++i)
            view.background[i] = number(objects.resolve(&color->array[i])).value_or(1.0);

    const Value* lights = objects.find(objects.find(dictionary, "LS"), "Subtype");
    view.lights = !(lights && lights->isName("None"));
    return view;
}

}

std::vector<Pdf3dAnnotation> findPdf3dViews(const uint8_t* data, std::size_t size) {
    Objects objects(std::string_view(reinterpret_cast<const char*>(data), size));

    std::vector<Pdf3dAnnotation> result;
    for (const Value* annotation : objects.annotations()) {
        // The view for the activation, or else the first of the list
        const Value* dictionary = objects.find(objects.find(objects.find(annotation, "RichMediaSettings"), "Activation"), "View");
        if (!dictionary) {
            const Value* views = objects.find(objects.find(annotation, "RichMediaContent"), "Views");
            if (views && !views->array.empty())
                dictionary = objects.resolve(&views->array[0]);
        }
        if (const auto view = readView(objects, dictionary)) {
            const Value* name = objects.find(annotation, "NM");
            result.push_back({ name && name->type == Value::String ? name->string : std::string(), *view });
        }
    }
    return result;
}

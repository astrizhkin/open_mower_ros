#include "hwcomm_proxy/replay_port.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <thread>

namespace hwcomm_proxy {
namespace {

/// Decode the `<hex>` column: pairs of hex digits, no separators (fixtures §2 grammar).
std::vector<uint8_t> decodeHex(const std::string &hex, size_t line_no) {
  if (hex.size() % 2 != 0) {
    std::ostringstream ss;
    ss << "uartlog/v1 line " << line_no << ": hex column has an odd number of characters";
    throw ReplayError(ss.str());
  }
  std::vector<uint8_t> out;
  out.reserve(hex.size() / 2);
  for (size_t i = 0; i < hex.size(); i += 2) {
    if (!std::isxdigit(static_cast<unsigned char>(hex[i])) ||
        !std::isxdigit(static_cast<unsigned char>(hex[i + 1]))) {
      std::ostringstream ss;
      ss << "uartlog/v1 line " << line_no << ": non-hex character in the data column";
      throw ReplayError(ss.str());
    }
    const int hi = std::isdigit(hex[i]) ? hex[i] - '0' : (std::tolower(hex[i]) - 'a' + 10);
    const int lo = std::isdigit(hex[i + 1]) ? hex[i + 1] - '0' : (std::tolower(hex[i + 1]) - 'a' + 10);
    out.push_back(static_cast<uint8_t>((hi << 4) | lo));
  }
  return out;
}

/// Pull `key=value` tokens out of a header line (the format puts them on the `#` lines).
void gatherHeaderFields(const std::string &line, std::vector<std::pair<std::string, std::string>> &fields) {
  std::istringstream is(line);
  std::string token;
  while (is >> token) {
    const auto eq = token.find('=');
    if (eq == std::string::npos || eq == 0) {
      continue;
    }
    fields.emplace_back(token.substr(0, eq), token.substr(eq + 1));
  }
}

}  // namespace

ReplayPort::ReplayPort(const std::string &path, Speed speed, bool allow_loss)
    : path_(path), speed_(speed), allow_loss_(allow_loss) {
  std::ifstream in(path_);
  if (!in) {
    throw ReplayError("cannot open fixture: " + path_);
  }

  bool saw_header = false;
  uint64_t declared_loss = 0;
  std::vector<std::pair<std::string, std::string>> header_fields;
  std::string line;
  size_t line_no = 0;

  while (std::getline(in, line)) {
    ++line_no;
    // Strip a trailing CR so CRLF-authored fixtures still parse (the tab split would not).
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty()) {
      continue;
    }
    if (line[0] == '#') {
      if (line.find("uartlog/v1") != std::string::npos) {
        saw_header = true;
      }
      gatherHeaderFields(line, header_fields);
      continue;
    }

    if (!saw_header) {
      // Records before any header would make a headerless file silently replayable.
      throw ReplayError("fixture has no `# uartlog/v1` header line before its first record (" + path_ + ", line " +
                        std::to_string(line_no) + ")");
    }

    std::vector<std::string> cols;
    std::istringstream cols_stream(line);
    std::string col;
    // The columns are TAB-separated by contract (fixtures §2); splitting on tabs specifically
    // is what keeps an empty hex column distinguishable from a missing one.
    size_t start = 0;
    while (true) {
      const size_t tab = line.find('\t', start);
      if (tab == std::string::npos) {
        cols.push_back(line.substr(start));
        break;
      }
      cols.push_back(line.substr(start, tab - start));
      start = tab + 1;
    }

    if (cols.size() < 2) {
      std::ostringstream ss;
      ss << "uartlog/v1 line " << line_no << ": expected at least 2 tab-separated columns, got " << cols.size();
      throw ReplayError(ss.str());
    }

    uint64_t epoch_ns = 0;
    try {
      epoch_ns = std::stoull(cols[0]);
    } catch (const std::exception &) {
      std::ostringstream ss;
      ss << "uartlog/v1 line " << line_no << ": first column is not an epoch-nanosecond integer: '" << cols[0] << "'";
      throw ReplayError(ss.str());
    }

    const std::string &kind = cols[1];
    if (kind == "FROM") {
      if (cols.size() < 3) {
        throw ReplayError("uartlog/v1 line " + std::to_string(line_no) + ": FROM record has no data column");
      }
      from_index_.push_back(Record{epoch_ns, decodeHex(cols[2], line_no)});
    } else if (kind == "TO") {
      // Captured by definition, never injected (fixtures §2 rule 1). Counted so a test can
      // assert that the fixture it loaded really carries no FROM-only surprises.
      ++to_record_count_;
    } else if (kind == "GAP") {
      ++gap_record_count_;
      if (cols.size() >= 3) {
        try {
          declared_loss += std::stoull(cols[2]);
        } catch (const std::exception &) {
          throw ReplayError("uartlog/v1 line " + std::to_string(line_no) + ": GAP column is not a byte count");
        }
      }
    } else if (kind == "CANFROM" || kind == "CANTO") {
      // The CAN variant of the same format belongs to the vcan seam (fixtures §H3). Serving it
      // through a serial replay would be a category error, so name it instead of ignoring it.
      throw ReplayError("uartlog/v1 line " + std::to_string(line_no) + ": " + kind +
                        " is a CAN record and cannot feed a serial replay port");
    } else {
      std::ostringstream ss;
      ss << "uartlog/v1 line " << line_no << ": unknown record kind '" << kind + "'";
      throw ReplayError(ss.str());
    }
  }

  if (!saw_header) {
    throw ReplayError("fixture has no `# uartlog/v1` header line: " + path_);
  }

  for (const auto &kv : header_fields) {
    if (kv.first == "iface") {
      iface_ = kv.second;
    } else if (kv.first == "protocol") {
      protocol_ = kv.second;
    } else if (kv.first == "provenance") {
      provenance_ = kv.second;
    } else if (kv.first == "rec_loss") {
      try {
        declared_loss += std::stoull(kv.second);
      } catch (const std::exception &) {
        throw ReplayError("fixture header rec_loss is not a byte count: " + kv.second);
      }
    }
  }

  if (declared_loss > 0 && !allow_loss_) {
    std::ostringstream ss;
    ss << "fixture declares loss (" << declared_loss << " bytes, " << gap_record_count_
       << " GAP records) and lossy fixtures may not be replayed without allowLoss(true) — "
          "fixtures-doc §2 rule 3: a lossy fixture may not silently pass a framing test";
    throw ReplayError(ss.str());
  }
}

void ReplayPort::open() {
  ++open_attempts_;
  if (open_refusals_ > 0) {
    --open_refusals_;
    // The same exception type the library throws when the node is not there (its
    // `IOException(file, line, description)` shape is reproduced with this file and line as
    // the throw site), so the driver's `catch (std::exception &e)` retry path is exercised
    // against a real serial exception rather than a bool.
    throw serial::IOException(__FILE__, __LINE__, "ReplayPort: refusing open (simulated absent device)");
  }
  open_ = true;
}

size_t ReplayPort::available() {
  if (!open_) {
    throw serial::PortNotOpenedException("ReplayPort::available() on a closed port");
  }
  while (from_pos_ < from_index_.size() && byte_pos_ >= from_index_[from_pos_].bytes.size()) {
    ++from_pos_;
    byte_pos_ = 0;
  }
  if (from_pos_ >= from_index_.size()) {
    return 0;
  }
  return from_index_[from_pos_].bytes.size() - byte_pos_;
}

std::vector<uint8_t> ReplayPort::read(size_t size) {
  if (!open_) {
    throw serial::PortNotOpenedException("ReplayPort::read() on a closed port");
  }
  if (size == 0) {
    return {};
  }

  // Move to the next record that still has bytes.
  while (from_pos_ < from_index_.size() && byte_pos_ >= from_index_[from_pos_].bytes.size()) {
    ++from_pos_;
    byte_pos_ = 0;
  }

  if (from_pos_ >= from_index_.size()) {
    // Silent position: block for the configured read timeout, then return empty. This is the
    // library's behavior on a quiet port, and it is what makes the driver's "read timeout in
    // the middle of a frame" and 1000 ms response-watchdog paths reachable from a fixture.
    // The wait is the library's own formula, not a made-up one: `Timeout` carries a constant
    // plus a per-byte multiplier (`serial.h:117-126`), and `simpleTimeout(100)` — what site 1
    // passes at `vesc_interface.cpp:41-43` — is (constant=100, multiplier=0).
    const uint64_t ms = timeout_.read_timeout_constant +
                        static_cast<uint64_t>(timeout_.read_timeout_multiplier) * size;
    if (ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    }
    return {};
  }

  const Record &rec = from_index_[from_pos_];
  if (speed_ == Speed::ONE_X && have_last_epoch_ && rec.epoch_ns > last_epoch_ns_) {
    const uint64_t delta_ns = rec.epoch_ns - last_epoch_ns_;
    // Clamp so a fixture with a bogus or enormous gap cannot hang a test forever; the clamp
    // is loud in the sense that the pacing is then not faithful, which is what ONE_X promises.
    constexpr uint64_t kMaxPaceNs = 2ULL * 1000ULL * 1000ULL * 1000ULL;
    std::this_thread::sleep_for(std::chrono::nanoseconds(std::min(delta_ns, kMaxPaceNs)));
  }
  if (speed_ == Speed::ONE_X) {
    last_epoch_ns_ = rec.epoch_ns;
    have_last_epoch_ = true;
  }

  const size_t remaining = rec.bytes.size() - byte_pos_;
  const size_t take = std::min(size, remaining);
  std::vector<uint8_t> out(rec.bytes.begin() + static_cast<std::ptrdiff_t>(byte_pos_),
                           rec.bytes.begin() + static_cast<std::ptrdiff_t>(byte_pos_ + take));
  byte_pos_ += take;
  return out;
}

size_t ReplayPort::write(const std::vector<uint8_t> &data) {
  if (!open_) {
    throw serial::PortNotOpenedException("ReplayPort::write() on a closed port");
  }
  // Captured, not echoed: nothing a driver writes comes back as FROM bytes. A fixture that
  // wants a device answer must say so in its own FROM records.
  written_.push_back(data);
  return data.size();
}

}  // namespace hwcomm_proxy

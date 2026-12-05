#ifndef DWM_H
#define DWM_H

#include "arrays.h"
#include "assembly.h"
#include "dwm_frames.h"
#include "dwm_regs.h"
#include "peripheral_hal.h"
#include "registers.h"
#include "resources.h"
#include "system.h"
#include <algorithm>
#include <array>
#include <concepts>
#include <cstring>
#include <expected>
#include <span>
#include <string_view>
#include <utility>
#include <tuple>
#include <type_traits>

// TODO: add noexcept to classes

namespace dw1000 {
// an exchange fails on the bus, in the air, or on a frame it didn't expect
enum class Error : uint8_t { Bus, Timeout, Receive, Length, Control, Kind };

constexpr Error bus_error(HAL::SpiError) { return Error::Bus; }

// what a listener can let pass and keep listening: a frame that isn't the one
// it waits for, or one the receiver couldn't make out. The bus failing, or the
// deadline, ends the exchange
constexpr bool passes(Error error) {
  return error != Error::Bus && error != Error::Timeout;
}

constexpr Error frame_error(mac::FrameError error) {
  switch (error) {
  case mac::FrameError::Length:
    return Error::Length;
  case mac::FrameError::Control:
    return Error::Control;
  case mac::FrameError::Kind:
    return Error::Kind;
  }

  std::unreachable();
}

// single-sided: half of what the initiator waited, less what the responder
// held the frame
constexpr double meters(Ticks round, Ticks reply) {
  constexpr double seconds_per_tick =
      static_cast<double>(Ticks::period::num) / Ticks::period::den;
  constexpr double speed_of_light = 299'792'458.0;

  return (static_cast<double>(round.count()) -
          static_cast<double>(reply.count())) /
         2.0 * seconds_per_tick * speed_of_light;
}
} // namespace dw1000

template <HAL::GenericSPIController SPI, HAL::GenericGPIOController GPIO,
          auto Pins, typename Bus>
class DWM {
public:
  static constexpr auto pins = Pins;

  using owns = Swarm::owns<SPI, GPIO>;
  using needs = Swarm::needs<Bus>;

  DWM(Swarm::Assembly<DWM> key, Bus &bus)
      : key_{key}, spi_{Swarm::make<SPI>(key, bus, Swarm::pin<"cs">(key))},
        gpio_{Swarm::make<GPIO>(key)} {
    hard_reset();
  }

  ~DWM() = default;
  DWM(const DWM &) = delete;
  void operator=(const DWM &) = delete;
  DWM(DWM &&) = delete;
  void operator=(DWM &&) = delete;

  enum class PreambleLength : uint8_t {
    LEN_64 = 0b01'00,
    LEN_128 = 0b01'01,
    LEN_256 = 0b01'10,
    LEN_512 = 0b01'11,
    LEN_1024 = 0b10'00,
    LEN_1536 = 0b10'01,
    LEN_2048 = 0b10'10,
    LEN_4096 = 0b11'00
  };

  static constexpr uint16_t PreambleLengthToUInt(PreambleLength pl) noexcept {
    switch (pl) {
    case PreambleLength::LEN_64:
      return 64;
    case PreambleLength::LEN_128:
      return 128;
    case PreambleLength::LEN_256:
      return 256;
    case PreambleLength::LEN_512:
      return 512;
    case PreambleLength::LEN_1024:
      return 1024;
    case PreambleLength::LEN_1536:
      return 1536;
    case PreambleLength::LEN_2048:
      return 2048;
    case PreambleLength::LEN_4096:
      return 4096;
    default:
      __builtin_unreachable();
    }

    return 0;
  }

  template <HAL::InterruptSignal Signal> void raise_on_irq(Signal &signal) {
    gpio_.raise_on_rising_edge(Swarm::pin<"irq">(key_), signal);
  }

  std::expected<uint32_t, HAL::SpiError> get_device_id() {
    return read<dw1000::Map::DEV_ID>().transform([](auto id) { return id.word; });
  }

  /*
   * Pulse Repetition Frequency
   */
  std::expected<PRF, HAL::SpiError> get_tx_prf() {
    return read<dw1000::Map::TX_FCTRL>().transform(
        [](auto fctrl) { return fctrl.template get<dw1000::TXPRF>(); });
  }

  std::expected<void, HAL::SpiError> set_tx_prf(PRF prf) {
    return modify<dw1000::Map::TX_FCTRL>(dw1000::TXPRF{prf});
  }

  std::expected<void, HAL::SpiError> set_identity(dw1000::Identity self) {
    return write<dw1000::Map::PANADR>(dw1000::SHORT_ADDR{self.address},
                                      dw1000::PAN_ID{self.pan});
  }

  // valid only once LDEDONE is set for the corresponding reception
  std::expected<dw1000::Timestamp, HAL::SpiError> get_rx_timestamp() {
    return read<dw1000::Map::RX_TIME>().transform(
        [](auto time) { return time.template get<dw1000::RX_STAMP>(); });
  }

  std::expected<dw1000::Timestamp, HAL::SpiError> get_tx_timestamp() {
    return read<dw1000::Map::TX_TIME>().transform(
        [](auto time) { return time.template get<dw1000::TX_STAMP>(); });
  }

  template <Registers::at<dw1000::Address> R>
    requires Registers::Word<R>
  [[nodiscard]] std::expected<Registers::value<R>, HAL::SpiError> read() {
    std::array<std::byte, R::bytes> rx{};

    return spi_.transfer_halfduplex(dw1000::header<R::address>(false), rx)
        .transform([&rx] { return Registers::decode<R>(rx); });
  }

  template <Registers::at<dw1000::Address> R, Registers::Field... Fs>
    requires Registers::writable_with<R, Fs...>
  [[nodiscard]] std::expected<void, HAL::SpiError> write(Fs... fs) {
    return spi_.transfer_halfduplex(
        Registers::frame<R>(dw1000::header<R::address>(true), fs...), {});
  }

  template <Registers::at<dw1000::Address> R>
  [[nodiscard]] std::expected<void, HAL::SpiError>
  write(Registers::assignment<R> assignment) {
    return spi_.transfer_halfduplex(
        Registers::frame<R>(dw1000::header<R::address>(true), assignment), {});
  }

  // two SPI transactions: the read is what keeps the fields it doesn't name
  template <Registers::at<dw1000::Address> R, Registers::Field... Fs>
    requires Registers::modifiable_with<R, Fs...>
  [[nodiscard]] std::expected<void, HAL::SpiError> modify(Fs... fs) {
    return read<R>().and_then([&](Registers::value<R> current) {
      const Registers::value<R> next{static_cast<typename R::word_type>(
          Registers::modify_word<R>(current.word, fs...))};

      return spi_.transfer_halfduplex(
          Registers::frame<R>(dw1000::header<R::address>(true), next), {});
    });
  }

  // a block is bytes, not fields: the span's extent is its length, so a
  // buffer longer than the register doesn't compile
  template <Registers::at<dw1000::Address> R, typename Byte, size_t N>
    requires Registers::Block<R> &&
             (R::access != Registers::Access::ReadOnly) &&
             std::same_as<std::remove_const_t<Byte>, std::byte> &&
             (N != std::dynamic_extent) && (N <= R::bytes)
  [[nodiscard]] std::expected<void, HAL::SpiError>
  write(std::span<Byte, N> data) {
    constexpr auto header = dw1000::header<R::address>(true);

    std::array<std::byte, header.size() + N> tx{};
    std::ranges::copy(header, tx.begin());
    std::ranges::copy(data, tx.begin() + header.size());

    return spi_.transfer_halfduplex(tx, {});
  }

  // the first `count` octets, capped at the buffer: a count that only arrives
  // at runtime (a received frame's length) can't overrun what the extent
  // already bounded
  template <Registers::at<dw1000::Address> R, size_t N>
    requires Registers::Block<R> && (N != std::dynamic_extent) &&
             (N <= R::bytes)
  [[nodiscard]] std::expected<void, HAL::SpiError>
  read(std::span<std::byte, N> out, size_t count = N) {
    return spi_.transfer_halfduplex(dw1000::header<R::address>(false),
                                    out.first(std::min(count, N)));
  }

  /*
   * Full device init for the default mode (channel 5, 16 MHz PRF, preamble 128,
   * 6.8 Mbps). Order matters: LDE microcode must be loaded from OTP before the
   * receiver is used, or RX timestamps are garbage (manual 2.5.5.10).
   */
  std::expected<void, HAL::SpiError> configure() {
    hard_reset();
    return load_lde()
        .and_then([this] { return write_all(dw1000::DEFAULT_CONFIG); })
        .and_then([this] { return set_tx_prf(PRF::MHZ_16); })
        .and_then([this] { return set_tx_bit_rate(BitRate::MBPS_68); })
        .and_then(
            [this] { return set_tx_preamble_length(PreambleLength::LEN_128); });
  }

  // Write payload to TX_BUFFER, set the frame length, start TX, wait for TXFRS.
  // TFLEN counts the payload and its 2-octet FCS
  template <size_t N>
    requires(N + 2 < (1u << dw1000::TFLEN::width))
  std::expected<void, dw1000::Error>
  transmit(const std::array<std::byte, N> &payload) {
    uint16_t frame_len = static_cast<uint16_t>(payload.size() + 2); // +2 FCS
    // abort any in-progress RX/TX first, else a stuck transceiver ignores
    // TXSTRT
    return force_idle()
        .and_then(
            [&] { return write<dw1000::Map::TX_BUFFER>(std::span{payload}); })
        .and_then([&] {
          return modify<dw1000::Map::TX_FCTRL>(
              dw1000::TFLEN{static_cast<uint8_t>(frame_len)});
        })
        .and_then([this] { return write<dw1000::Map::SYS_CTRL>(dw1000::TXSTRT{true}); })
        .transform_error(dw1000::bus_error)
        .and_then([this] {
          int budget_ms = 10;
          return poll_status<dw1000::TXFRS>(budget_ms);
        })
        .and_then([this] {
          return clear_status<dw1000::TXFRS>().transform_error(dw1000::bus_error);
        });
  }

  template <dw1000::mac::Message M>
  std::expected<void, dw1000::Error> send(const dw1000::mac::Header &header,
                                          const M &body) {
    return transmit(dw1000::mac::encode(header, body));
  }

  std::expected<void, HAL::SpiError> start_receive() {
    return force_idle().and_then(
        [this] { return write<dw1000::Map::SYS_CTRL>(dw1000::RXENAB{true}); });
  }

  // raw SYS_STATUS, for bring-up diagnostics
  std::expected<uint64_t, HAL::SpiError> read_sys_status() {
    return read_status();
  }

  // Enable RX, wait for a good frame, and read it only if it is M's length:
  // a frame cut to fit would decode as if it were whole
  template <dw1000::mac::Message M>
  std::expected<dw1000::mac::frame<M>, dw1000::Error>
  receive(int timeout_ms = 100) {
    int budget_ms = timeout_ms;

    return receive_within<M>(budget_ms);
  }

  // receive until a frame passes `wanted` or the deadline, so another pair's
  // exchange, or noise, costs time but doesn't end this one
  template <dw1000::mac::Message M, typename Wanted>
    requires std::predicate<Wanted, const dw1000::mac::Header &>
  std::expected<dw1000::mac::frame<M>, dw1000::Error> await(int timeout_ms,
                                                            Wanted wanted) {
    int budget_ms = timeout_ms;

    while (true) {
      auto frame = receive_within<M>(budget_ms);

      if (frame ? wanted(frame->header) : !dw1000::passes(frame.error())) {
        return frame;
      }
    }
  }

  /*
   * Single-sided two-way ranging, initiator side. Sends a poll, receives the
   * responder's reply-time, and returns distance in meters.
   *   t_round = rx(reply) - tx(poll)          [measured here]
   *   t_reply = tx(reply) - rx(poll)          [measured by responder, sent
   * back] tof     = (t_round - t_reply) / 2
   */
  std::expected<double, dw1000::Error>
  range(dw1000::Identity self, dw1000::ShortAddress peer, uint8_t sequence) {
    const dw1000::mac::Header poll{.sequence = sequence,
                                   .pan = self.pan,
                                   .destination = peer,
                                   .source = self.address};
    const auto answer = [self, peer, sequence](const dw1000::mac::Header &h) {
      return dw1000::mac::answers(self, peer, sequence, h);
    };

    return send(poll, dw1000::mac::Poll{})
        .and_then([this] { return tx_timestamp(); })
        .and_then([this, &answer](dw1000::Timestamp sent) {
          // timing reply: its rx timestamp is t_round's end
          return await<dw1000::mac::Reply>(20, answer)
              .and_then([this](const auto &) { return rx_timestamp(); })
              .transform([sent](dw1000::Timestamp heard) { return heard - sent; });
        })
        .and_then([this, &answer](dw1000::Ticks round) {
          return await<dw1000::mac::Final>(20, answer).transform(
              [round](const dw1000::mac::frame<dw1000::mac::Final> &final_frame) {
                return dw1000::meters(
                    round, dw1000::Ticks{final_frame.body
                                             .get<dw1000::mac::REPLY_TIME>()});
              });
        });
  }

  // Responder side: wait for a poll, send a timing reply, then a final frame
  // carrying t_reply = tx(reply) - rx(poll).
  std::expected<void, dw1000::Error> respond(dw1000::Identity self,
                                             int timeout_ms = 1000) {
    const auto to_me = [self](const dw1000::mac::Header &h) {
      return dw1000::mac::accepts(self, h);
    };

    return await<dw1000::mac::Poll>(timeout_ms, to_me).and_then(
        [this, self](const dw1000::mac::frame<dw1000::mac::Poll> &poll) {
          const dw1000::mac::Header back{.sequence = poll.header.sequence,
                                         .pan = self.pan,
                                         .destination = poll.header.source,
                                         .source = self.address};

          return rx_timestamp()
              .and_then([this, &back](dw1000::Timestamp heard) {
                return send(back, dw1000::mac::Reply{})
                    .and_then([this] { return tx_timestamp(); })
                    .transform(
                        [heard](dw1000::Timestamp sent) { return sent - heard; });
              })
              .and_then([this, &back](dw1000::Ticks reply) {
                return send(back, dw1000::mac::Final{
                                      dw1000::mac::REPLY_TIME{reply.count()}});
              });
        });
  }

private:
  template <dw1000::mac::Message M>
  std::expected<dw1000::mac::frame<M>, dw1000::Error>
  receive_within(int &budget_ms) {
    std::array<std::byte, M::wire::bytes> raw{};

    // clear any stale RX event bits first, else a leftover RXFCG makes
    // poll_status return immediately with no real frame
    return clear_status<dw1000::RXFCG, dw1000::RXDFR>(dw1000::RxErrors{})
        .and_then([this] { return start_receive(); })
        .transform_error(dw1000::bus_error)
        .and_then([&] { return poll_status<dw1000::RXFCG>(budget_ms); })
        .and_then([this] {
          return read<dw1000::Map::RX_FINFO>().transform_error(dw1000::bus_error);
        })
        .and_then([&](auto finfo) -> std::expected<void, dw1000::Error> {
          if (payload_length(finfo) != raw.size()) {
            return std::unexpected(dw1000::Error::Length);
          }

          return read<dw1000::Map::RX_BUFFER>(std::span{raw})
              .and_then([this] { return clear_status<dw1000::RXFCG, dw1000::RXDFR>(); })
              .transform_error(dw1000::bus_error);
        })
        .and_then([&] {
          return dw1000::mac::decode<M>(raw).transform_error(dw1000::frame_error);
        });
  }

  std::expected<dw1000::Timestamp, dw1000::Error> rx_timestamp() {
    return get_rx_timestamp().transform_error(dw1000::bus_error);
  }

  std::expected<dw1000::Timestamp, dw1000::Error> tx_timestamp() {
    return get_tx_timestamp().transform_error(dw1000::bus_error);
  }

  std::expected<uint64_t, HAL::SpiError> read_status() {
    return read<dw1000::Map::SYS_STATUS>().transform([](auto status) {
      return static_cast<uint64_t>(status.word);
    });
  }

  // RXFLE extends RXFLEN past the standard 127 octets, and the length counts
  // the 2-octet FCS, which RX_BUFFER holds but the frame doesn't
  static constexpr size_t
  payload_length(Registers::value<dw1000::Map::RX_FINFO> finfo) {
    const size_t length =
        (static_cast<size_t>(finfo.template get<dw1000::RXFLE>()) << 7) |
        finfo.template get<dw1000::RXFLEN>();

    return length >= 2 ? length - 2 : 0;
  }

  template <typename... Es>
  static constexpr bool any_of(Registers::value<dw1000::Map::SYS_STATUS> status,
                               std::tuple<Es...>) {
    return (status.template get<Es>() || ...);
  }

  // SYS_STATUS is write-1-to-clear; our event bits live in the low 4 octets
  template <typename... Fs, typename... Es>
  std::expected<void, HAL::SpiError> clear_status(std::tuple<Es...> = {}) {
    return write<dw1000::Map::SYS_STATUS>(Fs{true}..., Es{true}...);
  }

  // abort any in-progress TX/RX and return the transceiver to IDLE
  std::expected<void, HAL::SpiError> force_idle() {
    return write<dw1000::Map::SYS_CTRL>(dw1000::TRXOFF{true});
  }

  // poll SYS_STATUS until `mask` is set, an RX error appears, or the budget
  // runs out. Every read spends a millisecond of it, a hit included, so a
  // listener that keeps hearing frames it doesn't want still reaches its
  // deadline
  template <typename Event>
  std::expected<void, dw1000::Error> poll_status(int &budget_ms) {
    while (budget_ms > 0) {
      --budget_ms;

      auto s = read<dw1000::Map::SYS_STATUS>();
      if (!s) {
        return std::unexpected(dw1000::Error::Bus);
      }
      if (s->template get<Event>()) {
        return {};
      }
      if (any_of(*s, dw1000::RxErrors{})) {
        return std::unexpected(dw1000::Error::Receive);
      }
      gpio_.delay_ms(1);
    }
    return std::unexpected(dw1000::Error::Timeout);
  }

  // manual 2.5.5.10 Table 4: force sys clock, kick OTP->LDE, restore clock
  std::expected<void, HAL::SpiError> load_lde() {
    return write<dw1000::Map::PMSC_CTRL0>(dw1000::SYSCLKS{dw1000::SysClock::Xti},
                                  dw1000::LDE_LOAD_CLKS{0b11})
        .and_then([this] { return write<dw1000::Map::OTP_CTRL>(dw1000::LDELOAD{true}); })
        .and_then([this]() -> std::expected<void, HAL::SpiError> {
          gpio_.delay_ms(1); // >= 150 us
          return {};
        })
        .and_then([this] { return write<dw1000::Map::PMSC_CTRL0>(); });
  }

  // in order, stopping at the first write that fails
  template <typename... Rs>
  std::expected<void, HAL::SpiError>
  write_all(const std::tuple<Registers::assignment<Rs>...> &table) {
    return std::apply(
        [this](const auto &...entries) {
          std::expected<void, HAL::SpiError> result{};
          ((result = write(entries), result.has_value()) && ...);
          return result;
        },
        table);
  }

  void hard_reset() {
    const HAL::Pin reset = Swarm::pin<"reset">(key_);

    gpio_.set_direction(reset, HAL::PinMode::Output);
    gpio_.set_level(reset, HAL::Voltage::LOW);
    gpio_.delay_ms(10);
    gpio_.set_level(reset, HAL::Voltage::HIGH);
    gpio_.delay_ms(10);
  }

  std::expected<BitRate, HAL::SpiError> get_tx_bit_rate() {
    return read<dw1000::Map::TX_FCTRL>().transform(
        [](auto fctrl) { return fctrl.template get<dw1000::TXBR>(); });
  }

  std::expected<void, HAL::SpiError> set_tx_bit_rate(BitRate br) {
    return modify<dw1000::Map::TX_FCTRL>(dw1000::TXBR{br});
  }

  std::expected<uint16_t, HAL::SpiError> get_tx_preamble_length() {
    return read<dw1000::Map::TX_FCTRL>().transform([](auto fctrl) {
      uint8_t raw_psr = fctrl.template get<dw1000::TXPSR>();
      uint8_t raw_pe = fctrl.template get<dw1000::PE>();
      uint8_t psr_pe_combined = (raw_psr << 2) | raw_pe;

      return PreambleLengthToUInt(static_cast<PreambleLength>(psr_pe_combined));
    });
  }

  std::expected<void, HAL::SpiError> set_tx_preamble_length(PreambleLength pl) {
    uint8_t psr_pe_combined = static_cast<uint8_t>(pl);
    uint8_t raw_psr = (psr_pe_combined >> 2) & 0b11;
    uint8_t raw_pe = psr_pe_combined & 0b11;

    return modify<dw1000::Map::TX_FCTRL>(dw1000::TXPSR{raw_psr}, dw1000::PE{raw_pe});
  }

  [[no_unique_address]] Swarm::Assembly<DWM> key_;
  SPI spi_;
  GPIO gpio_;
};

#endif

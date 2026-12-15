import SwiftUI

/// The Stonewall asset pack's look: an industrial instrument panel. Olive steel,
/// glowing cyan screens, stamped labels, screws, keycap buttons and panel lamps.
enum Theme {
    static let panel = Color(hex: 0x55574d)
    static let panelDeep = Color(hex: 0x3d3f37)
    static let line = Color(hex: 0x1c1d19)
    static let rivet = Color(hex: 0x8a8c80)
    static let ink = Color(hex: 0xe8e4d4)
    static let inkDim = Color(hex: 0xc2c1ae)
    static let screen = Color(hex: 0x7fd6e6)
    static let screenBG = Color(hex: 0x0a1a1f)
    static let ok = Color(hex: 0x5cff8a)
    static let warn = Color(hex: 0xffb347)
    static let bad = Color(hex: 0xff4d3d)
    static let brassTop = Color(hex: 0xe6c98a)
    static let brassBottom = Color(hex: 0x8e6c33)

    /// Oswald: buttons, titles, stamped labels (uppercase, spaced out).
    static func display(_ size: CGFloat, _ weight: Font.Weight = .medium) -> Font {
        .custom("Oswald-Regular", size: size).weight(weight)
    }
    /// Share Tech Mono: readouts and body text.
    static func mono(_ size: CGFloat) -> Font { .custom("ShareTechMono-Regular", size: size) }
    /// Cormorant Garamond: the engraved brass name plate.
    static func serif(_ size: CGFloat) -> Font { .custom("CormorantGaramond-Light", size: size).weight(.bold) }
}

extension Color {
    init(hex: UInt32) {
        self.init(.sRGB,
                  red: Double((hex >> 16) & 0xff) / 255,
                  green: Double((hex >> 8) & 0xff) / 255,
                  blue: Double(hex & 0xff) / 255,
                  opacity: 1)
    }
}

/// Stamped label: Oswald, uppercase, letter-spaced.
struct Stamp: View {
    let text: String
    var size: CGFloat = 12
    var color: Color = Theme.inkDim
    init(_ text: String, size: CGFloat = 12, color: Color = Theme.inkDim) {
        self.text = text; self.size = size; self.color = color
    }
    var body: some View {
        Text(text.uppercased())
            .font(Theme.display(size))
            .tracking(size * 0.14)
            .foregroundColor(color)
            .shadow(color: .black, radius: 0, x: 0, y: 1)
    }
}

/// A screw head, as on the deck's modules.
struct Screw: View {
    var angle: Double = 35
    var body: some View {
        ZStack {
            Circle().fill(RadialGradient(colors: [Color(hex: 0xc9ccbb), Color(hex: 0x5a5c50), Color(hex: 0x2a2b24)],
                                         center: UnitPoint(x: 0.35, y: 0.35), startRadius: 0, endRadius: 7))
            Rectangle().fill(Color.black.opacity(0.55)).frame(width: 8, height: 1.3).rotationEffect(.degrees(angle))
        }
        .frame(width: 11, height: 11)
        .overlay(Circle().stroke(Color(hex: 0x15160f), lineWidth: 0.8))
    }
}

/// Raised faceplate module with four corner screws and a stamped title.
struct Module<Content: View>: View {
    let title: String
    var trailing: AnyView? = nil
    @ViewBuilder let content: Content

    var body: some View {
        VStack(alignment: .leading, spacing: 12) {
            HStack {
                Stamp(title, size: 14, color: Theme.ink)
                Spacer()
                if let trailing = trailing { trailing }
            }
            .padding(.bottom, 6)
            .overlay(Rectangle().fill(Color.black.opacity(0.35)).frame(height: 1), alignment: .bottom)
            content
        }
        .padding(.horizontal, 20)
        .padding(.vertical, 20)
        .background(
            RoundedRectangle(cornerRadius: 6)
                .fill(LinearGradient(colors: [Color(hex: 0x64665c), Color(hex: 0x4d4f45), Color(hex: 0x44463d)],
                                     startPoint: .topLeading, endPoint: .bottomTrailing))
                .overlay(RoundedRectangle(cornerRadius: 6).stroke(Color(hex: 0x1b1c16), lineWidth: 1))
                .overlay(RoundedRectangle(cornerRadius: 6).inset(by: 1).stroke(Color.white.opacity(0.12), lineWidth: 1))
                .shadow(color: Color(hex: 0x12130e), radius: 0, x: 0, y: 5)
                .shadow(color: .black.opacity(0.5), radius: 10, x: 0, y: 10)
        )
        .overlay(alignment: .topLeading) { Screw(angle: 35).padding(6) }
        .overlay(alignment: .topTrailing) { Screw(angle: -35).padding(6) }
        .overlay(alignment: .bottomLeading) { Screw(angle: -35).padding(6) }
        .overlay(alignment: .bottomTrailing) { Screw(angle: 35).padding(6) }
    }
}

/// Cyan phosphor readout on dark glass.
struct VFD: ViewModifier {
    var color: Color = Theme.screen
    func body(content: Content) -> some View {
        content
            .font(Theme.mono(15))
            .foregroundColor(color)
            .shadow(color: color.opacity(0.6), radius: 4)
            .padding(.horizontal, 10)
            .padding(.vertical, 7)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(
                RoundedRectangle(cornerRadius: 4).fill(Theme.screenBG)
                    .overlay(RoundedRectangle(cornerRadius: 4).stroke(Color(hex: 0x15160f), lineWidth: 2))
                    .shadow(color: .white.opacity(0.15), radius: 0, x: 0, y: 1)
            )
    }
}

extension View {
    func vfd(_ color: Color = Theme.screen) -> some View { modifier(VFD(color: color)) }
}

/// Steel keycap button with a solid bottom edge that sinks when pressed.
struct KeycapStyle: ButtonStyle {
    enum Kind { case steel, primary, danger }
    var kind: Kind = .steel
    @Environment(\.isEnabled) private var enabled

    private var colors: (Color, Color, Color, Color) {
        switch kind {
        case .steel: return (Color(hex: 0x5b5d52), Color(hex: 0x3f4139), Color(hex: 0x15160f), Theme.ink)
        case .primary: return (Color(hex: 0x2e7e52), Color(hex: 0x1c5234), Color(hex: 0x0d2c1a), Color(hex: 0xd8ffe6))
        case .danger: return (Color(hex: 0x8d3428), Color(hex: 0x5c1f17), Color(hex: 0x2e0f0a), Color(hex: 0xffd6cf))
        }
    }

    func makeBody(configuration: Configuration) -> some View {
        let (top, bottom, edge, text) = colors
        let pressed = configuration.isPressed
        return configuration.label
            .font(Theme.display(15))
            .tracking(1.6)
            .textCase(.uppercase)
            .foregroundColor(text)
            .padding(.horizontal, 16)
            .frame(minHeight: 46)
            .frame(maxWidth: .infinity)
            .background(
                RoundedRectangle(cornerRadius: 6)
                    .fill(LinearGradient(colors: [top, bottom], startPoint: .top, endPoint: .bottom))
                    .overlay(RoundedRectangle(cornerRadius: 6).stroke(Color(hex: 0x0b0c08), lineWidth: 1))
                    .shadow(color: edge, radius: 0, x: 0, y: pressed ? 1 : 4)
            )
            .offset(y: pressed ? 3 : 0)
            .opacity(enabled ? 1 : 0.35)
            .animation(.easeOut(duration: 0.06), value: pressed)
    }
}

/// Rectangular panel lamp; lit = full colour with a glow.
struct Lamp: View {
    let color: Color
    let on: Bool
    var label: String? = nil
    var body: some View {
        VStack(spacing: 3) {
            RoundedRectangle(cornerRadius: 2)
                .fill(on ? color : color.opacity(0.18))
                .frame(width: 46, height: 18)
                .overlay(RoundedRectangle(cornerRadius: 2).stroke(Color.black, lineWidth: 1))
                .shadow(color: on ? color.opacity(0.8) : .clear, radius: 8)
            if let label = label { Stamp(label, size: 9) }
        }
    }
}

/// Push key with a neon tell-tale, for on/off and pick-one choices.
struct PushKey: View {
    let title: String
    let lit: Bool
    var neon: Color = Theme.ok
    let action: () -> Void
    var body: some View {
        Button(action: action) {
            VStack(spacing: 6) {
                Capsule().fill(lit ? neon : neon.opacity(0.14))
                    .frame(width: 30, height: 8)
                    .overlay(Capsule().stroke(neon.opacity(0.3), lineWidth: 1))
                    .shadow(color: lit ? neon : .clear, radius: 6)
                Text(title.uppercased())
                    .font(Theme.display(12))
                    .tracking(1.4)
                    .foregroundColor(lit ? Theme.ink : Theme.inkDim)
                    .multilineTextAlignment(.center)
            }
            .padding(.horizontal, 10)
            .padding(.vertical, 9)
            .frame(maxWidth: .infinity, minHeight: 52)
            .background(
                RoundedRectangle(cornerRadius: 4)
                    .fill(LinearGradient(colors: [Color(hex: 0x0d0e0a), Color(hex: 0x1a1b15)], startPoint: .top, endPoint: .bottom))
                    .overlay(RoundedRectangle(cornerRadius: 4).stroke(Color.black, lineWidth: 1))
            )
        }
        .buttonStyle(.plain)
    }
}

/// The brass name plate.
struct NamePlate: View {
    let text: String
    var body: some View {
        Text(text)
            .font(Theme.serif(26))
            .tracking(2)
            .foregroundColor(Color(hex: 0x3a2a0e))
            .shadow(color: .white.opacity(0.45), radius: 0, x: 0, y: 1)
            .padding(.horizontal, 24)
            .padding(.vertical, 5)
            .background(
                RoundedRectangle(cornerRadius: 4)
                    .fill(LinearGradient(colors: [Theme.brassTop, Color(hex: 0xb8914b), Theme.brassBottom], startPoint: .top, endPoint: .bottom))
                    .overlay(RoundedRectangle(cornerRadius: 4).stroke(Color(hex: 0x4a3818), lineWidth: 1))
                    .shadow(color: Color(hex: 0x2a2b24), radius: 0, x: 0, y: 3)
            )
            .overlay(alignment: .leading) { Screw().scaleEffect(0.8).padding(.leading, 5) }
            .overlay(alignment: .trailing) { Screw(angle: -35).scaleEffect(0.8).padding(.trailing, 5) }
    }
}

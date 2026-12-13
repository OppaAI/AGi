# Phone Capture (Telegram)

The phone bot is a capture point, not a second assistant. It appends whatever
you send to `agenda/inbox/YYYY-MM-DD.md` with `source: phone`. - The desktop dashboard or Hermes Inspiration page shows it; `agi-review` includes it.

## One-time setup

1. In Telegram, message **@BotFather** and send `/newbot`. Choose a name and a
   username ending in `bot`. Copy the token it gives you.
2. On the PC, run:

   ```sh
   agi-telegram-setup
   ```

3. Paste the bot token when prompted (it is not echoed). The script stores it in
   `~/.agi/telegram.env` with mode 600 and starts the user service
   `agi-telegram-bot.service`.
4. Find your bot in Telegram (search the username you chose) and send `/start`.
   The first chat that sends `/start` is registered automatically.
5. Send any test sentence. The bot replies `Saved to ...`, and the dashboard
   Inbox should show it.

Everyday use: send a brain pop-up from the Telegram app. No need to open Hermes
on the phone. Triage it on the PC with `agi-review` or the dashboard.

## Check it

```sh
systemctl --user status agi-telegram-bot.service --no-pager
tail -n 30 ~/.local/share/systemd/user/agi-telegram-bot.service.log 2>/dev/null || true
```

Or use the journal:

```sh
journalctl --user -u agi-telegram-bot.service -n 30 --no-pager
```

## If it does not work

- **No token / service exits:** rerun `agi-telegram-setup`; check
  `~/.agi/telegram.env` exists and is mode 600.
- **Registered wrong chat:** remove `~/.agi/telegram.allow`, restart the service,
  and send `/start` from the correct chat.
- **Bot does not reply while the PC is off:** Telegram stores updates for about
  24 hours. When the PC is back on, the bot polls and processes them. Longer
  outages mean missed messages.
- **You use Discord or another app:** say so; the same inbox pattern can be
  wired to that channel instead.

## Privacy

The token is a secret. Keep it in `~/.agi/telegram.env`, never in the repo or a
chat log. Captures land in `agenda/inbox/` on the PC; if you commit the repo,
decide whether that inbox should be ignored or trimmed before pushing.
